// BLE control: NimBLE GATT server with LE Secure Connections pairing (6-digit build-time passkey).
// See README.md for the service and characteristics.
#pragma once

#include <stdbool.h>

void ble_start(void);

int ble_connection_count(void);
int ble_bond_count(void);
const char *ble_name(void);

// New phones can pair only while the pairing window is open.
bool ble_pairing_is_open(void);
void ble_pairing_open(void);   // any task
void ble_forget_all(void);     // any task: drops every paired phone

// True when the build used the generic passkey 111111.
bool ble_passkey_is_default(void);
