// Stub for porting VaN3Twin traci-client: the subset of the ASN.1 StationType
// (ETSI CDD) values that traci-client uses, with the same numbers.
#ifndef STATION_TYPE_STUB_H
#define STATION_TYPE_STUB_H

typedef enum StationType
{
    StationType_unknown = 0,
    StationType_pedestrian = 1,
    StationType_passengerCar = 5,
    StationType_roadSideUnit = 15
} e_StationType;

typedef long StationType_t;

#endif
