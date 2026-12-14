#include "car.h"

#include "sdkconfig.h"

#if CONFIG_EVC_CAR_AUDI_A6_C7
const car_def_t *const g_car = &car_audi_a6_c7;
#else
const car_def_t *const g_car = NULL;
#endif
