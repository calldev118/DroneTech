/* icm42688.h: the TDK InvenSense ICM-42688-P registers used here (datasheet DS-000347,
 * user bank 0). A read sets bit 7 of the first byte; the address then increments. */
#ifndef ICM42688_H
#define ICM42688_H
#define ICM_DEVICE_CONFIG  0x11   /* bit 0: soft reset                          */
#define ICM_TEMP_DATA1     0x1D   /* temperature, then accel X/Y/Z, gyro X/Y/Z  */
#define ICM_PWR_MGMT0      0x4E   /* 0x0F: gyro and accel in low-noise mode     */
#define ICM_GYRO_CONFIG0   0x4F   /* [7:5] range, [3:0] output data rate        */
#define ICM_ACCEL_CONFIG0  0x50
#define ICM_WHO_AM_I       0x75   /* reads 0x47                                 */
#define ICM_WHO_AM_I_VALUE 0x47
#define ICM_READ           0x80
#define ICM_ODR_1KHZ       0x06
#define ICM_GYRO_LSB_PER_DPS 16.4f  /* at +/-2000 deg/s                         */
#define ICM_ACCEL_LSB_PER_G  2048.0f /* at +/-16 g                              */
#define ICM_TEMP_LSB_PER_C   132.48f /* T = raw / 132.48 + 25                    */
#endif
