/* Lab 42.3 cross-check: encode RD-2's Remote ID messages with the Open Drone ID
 * reference library (opendroneid-core-c, Apache-2.0, cloned into tools/opendroneid)
 * and print each 25-byte message in hex, so that remote_id.py can compare its own
 * encoder byte for byte. Lab 42.3 does not run it: build and run it on your own
 * computer with RD-2's values (RD2 in remote_id.py), then compare with Lab 42.3's hex:
 *   ./a.out UA-RD2-DEMO-0042 IND-OP-DEMO-0001 17.4562871 78.6012345 612.3 598.7 25
 *           135 5.0 -0.5 1234.5 17.4551234 78.6001234 250000000
 *
 * build: gcc -O1 -I tools/opendroneid/libopendroneid rid_check.c \
 *            tools/opendroneid/libopendroneid/opendroneid.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "opendroneid.h"

static void hex(const char *name, const void *p, int n)
{
    const unsigned char *b = p;
    printf("%s ", name);
    for (int i = 0; i < n; i++)
        printf("%02x", b[i]);
    printf("\n");
}

int main(int argc, char **argv)
{
    if (argc != 15) {
        fprintf(stderr, "usage: uas_id op_id lat lon alt_baro alt_geo height dir "
                        "speed vspeed ts op_lat op_lon sys_ts\n");
        return 2;
    }
    ODID_BasicID_data b;     ODID_BasicID_encoded be;
    ODID_Location_data l;    ODID_Location_encoded le;
    ODID_System_data s;      ODID_System_encoded se;
    ODID_OperatorID_data o;  ODID_OperatorID_encoded oe;

    odid_initBasicIDData(&b);
    b.IDType = ODID_IDTYPE_CAA_REGISTRATION_ID;
    b.UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    strncpy(b.UASID, argv[1], ODID_ID_SIZE);
    if (encodeBasicIDMessage(&be, &b) != ODID_SUCCESS) return 1;

    odid_initLocationData(&l);
    l.Status = ODID_STATUS_AIRBORNE;
    l.Latitude = atof(argv[3]);       l.Longitude = atof(argv[4]);
    l.AltitudeBaro = atof(argv[5]);   l.AltitudeGeo = atof(argv[6]);
    l.HeightType = ODID_HEIGHT_REF_OVER_TAKEOFF;
    l.Height = atof(argv[7]);         l.Direction = atof(argv[8]);
    l.SpeedHorizontal = atof(argv[9]); l.SpeedVertical = atof(argv[10]);
    l.HorizAccuracy = ODID_HOR_ACC_3_METER;  l.VertAccuracy = ODID_VER_ACC_10_METER;
    l.BaroAccuracy = ODID_VER_ACC_3_METER;   l.SpeedAccuracy = ODID_SPEED_ACC_1_METERS_PER_SECOND;
    l.TSAccuracy = ODID_TIME_ACC_0_1_SECOND; l.TimeStamp = atof(argv[11]);
    if (encodeLocationMessage(&le, &l) != ODID_SUCCESS) return 1;

    odid_initSystemData(&s);
    s.OperatorLocationType = ODID_OPERATOR_LOCATION_TYPE_LIVE_GNSS;
    s.ClassificationType = ODID_CLASSIFICATION_TYPE_UNDECLARED;
    s.OperatorLatitude = atof(argv[12]); s.OperatorLongitude = atof(argv[13]);
    s.AreaCount = 1; s.AreaRadius = 0; s.AreaCeiling = -1000; s.AreaFloor = -1000;
    s.OperatorAltitudeGeo = atof(argv[6]) - atof(argv[7]);
    s.Timestamp = (uint32_t) strtoul(argv[14], NULL, 10);
    if (encodeSystemMessage(&se, &s) != ODID_SUCCESS) return 1;

    odid_initOperatorIDData(&o);
    o.OperatorIdType = ODID_OPERATOR_ID;
    strncpy(o.OperatorId, argv[2], ODID_ID_SIZE);
    if (encodeOperatorIDMessage(&oe, &o) != ODID_SUCCESS) return 1;

    hex("basic", &be, ODID_MESSAGE_SIZE);
    hex("location", &le, ODID_MESSAGE_SIZE);
    hex("system", &se, ODID_MESSAGE_SIZE);
    hex("operator", &oe, ODID_MESSAGE_SIZE);
    return 0;
}
