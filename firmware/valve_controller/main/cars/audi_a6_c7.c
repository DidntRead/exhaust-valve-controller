// Audi A6 C7 (4G), 2011-2018, MLB platform.
//
// Signals taken from an Audi MLB DBC for the powertrain CAN (DBName D4_CAN_Antrieb; B8 / Q5 / D4 / C7).
// Message and signal names are given so they can be looked up there. Before trusting them, confirm on the
// car that they reach the bus at the J2 tap: with the sniffer there, type 'only 5F8 105 107'. If one is
// missing, the alternatives are below.
//
// Drive Select ("Charisma" in VAG naming): the Engine sound setting, as reported by the interior sound
// actuator (SAK, "MLB Soundaktuator (Innen)"). This needs a car with the sound actuator, i.e. one that
// offers Engine sound in Drive Select; without it 0x5F8 never appears and Auto holds the park position.
//  - Individual has no value of its own: the actuator reports the Engine sound chosen in Individual
//    (Comfort, Auto or Dynamic), so the valves follow that, and the Individual line of the RPM map is not
//    used on this car.
//  - Efficiency comes from a separate flag, MO_Effizienzmodus, which overrides the sound setting.
//  - The DBC documents program 1/2/3 = Comfort/Auto/Dynamic for the engine, gearbox and dampers but not
//    for the sound actuator; the same numbering is assumed. Check it with the sniffer.
//  - Alternatives: the engine's own program, Motor_05 (0x30E) MO_Charisma_FahrPr, byte 5 & 0x07, 50 ms;
//    or the coordinator's request, Charisma_01 (0x385) CHA_Ziel_FahrPr_SAK, byte 7 & 0x07. Charisma_01 is
//    only sent when the Drive Select button is pressed and 5 times at ignition on, so it can't be used
//    with a timeout.
//
// RPM: MO_Drehzahl_01, 0.25 rpm per bit. Raw 0xFFFF means error, and MO_QBit_Drehzahl_01 marks a
// substitute or init value. Either one makes the RPM unknown, so Auto then holds the park position.
// Alternative: Motor_12 (0xA8), MO_Drehzahl_01 at start bit 48, 16 bits, Intel, scale 0.25,
// QBit at bit 47.

#include "car.h"

// SAK_01 (0x5F8, 1000 ms), SAK_Charisma_FahrPr: start bit 16, 3 bits, Intel -> byte 2, mask 0x07.
// 0 = "nicht_belegt"; 1/2/3 assumed Comfort/Auto/Dynamic as for the other Drive Select systems.
static const car_enum_value_t k_drive_values[] = {
    { 0x01, DRIVE_COMFORT },
    { 0x02, DRIVE_AUTO },
    { 0x03, DRIVE_DYNAMIC },
};

const car_def_t car_audi_a6_c7 = {
    .name = "Audi A6 C7 (4G)",
    .bitrate = 500000,
    .drive_mode = {
        .id = 0x5F8,
        .byte = 2,
        .mask = 0x07,
        .values = k_drive_values,
        .value_count = sizeof k_drive_values / sizeof k_drive_values[0],
        .timeout_ms = 2500,   // sent once a second: allow one lost frame
    },
    // Motor_04 (0x107, 20 ms), MO_Effizienzmodus: bit 36 -> byte 4, mask 0x10. 1 = "Effizienz_Modus".
    .mode_flag = {
        .id = 0x107,
        .bit = { .byte = 4, .mask = 0x10 },
        .mode = DRIVE_EFFICIENCY,
    },
    // Motor_03 (0x105, 10-20 ms), MO_Drehzahl_01: start bit 16, 16 bits, Intel, scale 0.25.
    // MO_QBit_Drehzahl_01: bit 15 -> byte 1, mask 0x80.
    .rpm = {
        .id = 0x105,
        .start_bit = 16,
        .length = 16,
        .big_endian = false,
        .scale = 0.25f,
        .offset = 0.0f,
        .has_error_raw = true,
        .error_raw = 0xFFFF,
        .invalid_bit = { .byte = 1, .mask = 0x80 },
    },
};
