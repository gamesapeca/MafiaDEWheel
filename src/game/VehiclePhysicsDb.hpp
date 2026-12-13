#pragma once
#include <cstddef>

namespace MafiaWheel::Game {

struct VehiclePhysicsProfile {
    const char* id;
    float massKg;
    float comY;
    float comZ;
    float motorPower;
    float rpmMin;
    float rpmMax;
    float rpmMaxMax;
    float steerAngleMaxLo;
    float steerAngleMaxHi;
    float kpCaster;
    float kpInclination;
    float tyreLateralStiffness;
    float gripCoeff;
    float rearGripCoeff;
    float frontSpringK;
    float frontSpringLengthCm;
    float frontDamperBound;
    float frontDamperRebound;
    float frontAxleMassKg;
    float frontDrumInertia;
    float brakeReactionSec;
    float starterShakeCoeff;
    float diffViscous;
    int gearCount;
    bool isFwd;
    bool diffLocked;
    bool exhaustBackfire;
};

inline constexpr VehiclePhysicsProfile kVehiclePhysicsDb[] = {
    {"berkley_810", 1656.0f, 0.400f, 0.380f, 93.0f, 500.0f, 3500.0f, 4800.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 50000.0f, 17.0f, 3000.0f, 3000.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, true, false, false},
    {"bolt_ace", 680.0f, 0.250f, 0.180f, 15.0f, 500.0f, 1600.0f, 2200.0f, 45.0f, 10.0f, 0.00f, 0.00f, 60.0f, 1.05f, 1.05f, 20000.0f, 16.0f, 800.0f, 800.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 3, false, false, false},
    {"bolt_ace_pickup", 630.0f, 0.250f, 0.180f, 15.0f, 500.0f, 1600.0f, 2200.0f, 45.0f, 10.0f, 0.00f, 0.00f, 60.0f, 1.05f, 1.05f, 20000.0f, 16.0f, 800.0f, 800.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 3, false, false, false},
    {"bolt_cooler", 1210.0f, -0.100f, 0.350f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.90f, 0.90f, 38000.0f, 18.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_delivery", 1070.0f, 0.200f, 0.350f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.90f, 0.90f, 38000.0f, 18.0f, 1000.0f, 1000.0f, 30.0f, 0.2550f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_delivery_amb", 1070.0f, 0.200f, 0.350f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.90f, 0.90f, 38000.0f, 18.0f, 1000.0f, 1000.0f, 30.0f, 0.2550f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_hearse", 1420.0f, 0.400f, 0.400f, 45.0f, 600.0f, 2600.0f, 3800.0f, 45.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.95f, 0.95f, 38000.0f, 13.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 5, false, false, false},
    {"bolt_mail", 1230.0f, -0.100f, 0.350f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.90f, 0.90f, 38000.0f, 18.0f, 1000.0f, 1000.0f, 30.0f, 0.3618f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_model_b", 1030.0f, 0.150f, 0.470f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 35000.0f, 15.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_pickup", 1030.0f, 0.150f, 0.470f, 30.0f, 600.0f, 2200.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 38000.0f, 18.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"bolt_truck", 1800.0f, 0.300f, 0.300f, 35.0f, 600.0f, 2200.0f, 3000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 50000.0f, 25.0f, 2000.0f, 3000.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 5, false, false, false},
    {"bolt_truck_scripted_farm", 1800.0f, 0.300f, 0.300f, 35.0f, 600.0f, 2200.0f, 3000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 50000.0f, 25.0f, 2000.0f, 3000.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 5, false, false, false},
    {"bolt_v8", 1120.0f, 0.250f, 0.280f, 60.0f, 600.0f, 3800.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 32000.0f, 18.0f, 1200.0f, 1200.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"box_trailer", 6000.0f, 0.000f, 1.200f, 60.0f, 700.0f, 3300.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.90f, 0.90f, 150000.0f, 20.0f, 3500.0f, 3500.0f, 50.0f, 0.4937f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"brubaker_forte", 1070.0f, 0.400f, 0.400f, 227.0f, 800.0f, 6000.0f, 7000.0f, 40.0f, 10.0f, 5.00f, -7.00f, 60.0f, 1.10f, 1.10f, 70000.0f, 11.0f, 2500.0f, 1500.0f, 15.0f, 0.2642f, 0.20f, 1.00f, 0.0f, 4, false, false, true},
    {"bulworth_packhard", 3200.0f, 0.300f, 0.700f, 65.0f, 600.0f, 2700.0f, 3500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.95f, 0.95f, 70000.0f, 20.0f, 3000.0f, 3000.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 5, false, false, false},
    {"bulworth_sentry", 3200.0f, 0.300f, 0.700f, 81.0f, 600.0f, 3000.0f, 4000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 70000.0f, 25.0f, 2000.0f, 3000.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 5, false, false, false},
    {"carrozella_c_series", 950.0f, 0.300f, 0.450f, 158.0f, 700.0f, 3700.0f, 5200.0f, 40.0f, 10.0f, 5.00f, 3.00f, 60.0f, 1.12f, 1.12f, 60000.0f, 11.0f, 5000.0f, 3000.0f, 15.0f, 0.2642f, 0.20f, 1.00f, 0.0f, 4, false, false, true},
    {"celeste_mark_5", 1350.0f, 0.450f, 0.330f, 86.0f, 800.0f, 3400.0f, 4500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.10f, 50000.0f, 16.0f, 2500.0f, 5000.0f, 15.0f, 0.3297f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
    {"crazy_horse", 935.0f, -0.150f, 0.550f, 320.0f, 600.0f, 5000.0f, 6000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.20f, 1.80f, 50000.0f, 10.0f, 3000.0f, 3000.0f, 30.0f, 0.3732f, 0.40f, 1.50f, 50.0f, 4, false, false, true},
    {"culver_airmaster", 1696.0f, 0.200f, 0.350f, 86.0f, 600.0f, 3400.0f, 4600.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.02f, 1.02f, 55000.0f, 18.0f, 1500.0f, 1500.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"disorder", 835.0f, 0.200f, 0.350f, 75.0f, 800.0f, 3500.0f, 4500.0f, 33.0f, 5.0f, 0.00f, 0.00f, 60.0f, 1.10f, 1.10f, 40000.0f, 12.0f, 1500.0f, 1500.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, true, true},
    {"eckhart_crusader", 2340.0f, 0.100f, 0.530f, 144.0f, 500.0f, 3800.0f, 5000.0f, 50.0f, 10.0f, 5.00f, 3.00f, 60.0f, 1.07f, 1.07f, 60000.0f, 17.0f, 1500.0f, 1500.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"eckhart_elite", 2124.0f, 0.430f, 0.380f, 97.0f, 700.0f, 3300.0f, 4500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.13f, 1.13f, 65000.0f, 14.0f, 2000.0f, 5000.0f, 30.0f, 0.2990f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
    {"eckhart_fletcher", 2314.0f, 0.400f, 0.500f, 130.0f, 600.0f, 3800.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 65000.0f, 16.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"falconer_classic", 2500.0f, 0.000f, 0.330f, 112.0f, 500.0f, 3400.0f, 4600.0f, 50.0f, 10.0f, 5.00f, 3.00f, 60.0f, 1.00f, 1.00f, 65000.0f, 16.0f, 1500.0f, 1500.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"flame_spear", 1925.0f, 0.500f, 0.450f, 374.0f, 500.0f, 2200.0f, 2800.0f, 40.0f, 10.0f, 3.00f, 0.00f, 60.0f, 1.15f, 1.15f, 120000.0f, 8.0f, 5000.0f, 5000.0f, 15.0f, 0.3082f, 0.20f, 1.00f, 0.0f, 4, false, false, true},
    {"hank_a", 4500.0f, 0.800f, 0.700f, 77.0f, 600.0f, 2000.0f, 3000.0f, 50.0f, 10.0f, 0.00f, 0.00f, 60.0f, 0.90f, 0.90f, 90000.0f, 20.0f, 5000.0f, 5000.0f, 15.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 5, false, false, false},
    {"houston_coupe", 1100.0f, 0.250f, 0.300f, 74.0f, 700.0f, 3800.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.10f, 40000.0f, 14.0f, 1500.0f, 2500.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"lassiter_v16", 2750.0f, -0.100f, 0.380f, 123.0f, 500.0f, 3400.0f, 5000.0f, 50.0f, 10.0f, 5.00f, 3.00f, 60.0f, 1.03f, 1.03f, 65000.0f, 17.0f, 1500.0f, 1500.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"lassiter_v16_appolyon", 2760.0f, 0.100f, 0.300f, 149.0f, 600.0f, 3800.0f, 4900.0f, 35.0f, 10.0f, 5.00f, -5.00f, 60.0f, 1.15f, 1.15f, 80000.0f, 18.0f, 3000.0f, 6000.0f, 30.0f, 0.2990f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
    {"lassiter_v16_roadster", 2400.0f, 0.300f, 0.350f, 123.0f, 500.0f, 3400.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.05f, 1.05f, 60000.0f, 18.0f, 1500.0f, 1500.0f, 15.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"manta_prototype", 2100.0f, 0.200f, 0.380f, 139.0f, 500.0f, 3500.0f, 4800.0f, 40.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.10f, 50000.0f, 19.0f, 3000.0f, 5000.0f, 30.0f, 0.7711f, 0.30f, 1.00f, 0.0f, 4, true, false, false},
    {"mutagen", 1830.0f, 0.350f, 0.320f, 250.0f, 100.0f, 7000.0f, 10000.0f, 40.0f, 10.0f, 0.00f, 3.00f, 60.0f, 1.10f, 1.10f, 60000.0f, 15.0f, 2000.0f, 2000.0f, 15.0f, 0.2990f, 0.20f, 0.00f, 0.0f, 2, false, false, false},
    {"parry_bus", 5600.0f, 0.000f, 0.650f, 72.0f, 600.0f, 2200.0f, 3000.0f, 50.0f, 10.0f, 3.00f, 3.00f, 60.0f, 0.90f, 0.90f, 140000.0f, 20.0f, 4000.0f, 4000.0f, 30.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 4, false, false, false},
    {"samson_drifter", 1610.0f, 0.150f, 0.320f, 261.0f, 600.0f, 5000.0f, 5700.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.10f, 32000.0f, 25.0f, 2000.0f, 5000.0f, 10.0f, 0.2753f, 0.20f, 1.00f, 50.0f, 4, false, false, true},
    {"samson_tanker", 5300.0f, 0.300f, 0.500f, 52.0f, 600.0f, 1800.0f, 3000.0f, 50.0f, 10.0f, 0.00f, 0.00f, 60.0f, 0.90f, 0.90f, 90000.0f, 25.0f, 2000.0f, 2000.0f, 15.0f, 0.2990f, 0.40f, 1.00f, 0.0f, 5, false, false, false},
    {"shubert_e_six", 1280.0f, 0.300f, 0.350f, 60.0f, 700.0f, 3300.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 27000.0f, 21.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_e_six_det", 1280.0f, 0.300f, 0.350f, 60.0f, 700.0f, 3300.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 27000.0f, 21.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_e_six_p", 1280.0f, 0.300f, 0.350f, 60.0f, 700.0f, 3300.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 27000.0f, 21.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_e_six_taxi", 1280.0f, 0.300f, 0.350f, 63.0f, 700.0f, 3200.0f, 5000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.02f, 1.02f, 27000.0f, 21.0f, 1500.0f, 3000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_frigate", 1309.0f, 0.100f, 0.380f, 179.0f, 600.0f, 5600.0f, 6500.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.00f, 1.00f, 50000.0f, 11.0f, 3000.0f, 5000.0f, 30.0f, 0.2990f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_six", 1220.0f, 0.150f, 0.450f, 42.0f, 600.0f, 2600.0f, 3800.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.97f, 0.97f, 35000.0f, 15.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_six_det", 1220.0f, 0.150f, 0.450f, 42.0f, 600.0f, 2600.0f, 3800.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.97f, 0.97f, 35000.0f, 15.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_six_p", 1220.0f, 0.150f, 0.450f, 42.0f, 600.0f, 2600.0f, 3800.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.97f, 0.97f, 35000.0f, 15.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"shubert_six_taxi", 1220.0f, 0.150f, 0.450f, 42.0f, 600.0f, 2600.0f, 3800.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 0.97f, 0.97f, 35000.0f, 15.0f, 1000.0f, 1000.0f, 30.0f, 0.2990f, 0.30f, 1.00f, 0.0f, 4, false, false, false},
    {"smith_moray", 1510.0f, 0.100f, 0.330f, 202.0f, 650.0f, 4800.0f, 5600.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.10f, 38000.0f, 16.0f, 3000.0f, 5000.0f, 10.0f, 0.2858f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
    {"smith_thrower", 1619.0f, 0.100f, 0.280f, 168.0f, 800.0f, 4800.0f, 6000.0f, 50.0f, 10.0f, 8.00f, 3.00f, 60.0f, 1.10f, 1.20f, 40000.0f, 18.0f, 2000.0f, 5000.0f, 10.0f, 0.2858f, 0.20f, 1.00f, 20.0f, 4, false, false, false},
    {"smith_v12", 2041.0f, 0.100f, 0.300f, 93.0f, 500.0f, 3400.0f, 4200.0f, 50.0f, 10.0f, 3.00f, 2.00f, 60.0f, 1.00f, 1.00f, 60000.0f, 15.0f, 1500.0f, 1500.0f, 15.0f, 0.3172f, 0.30f, 1.00f, 0.0f, 4, true, false, false},
    {"smith_v12_chicago", 2041.0f, 0.100f, 0.350f, 93.0f, 500.0f, 3400.0f, 4200.0f, 50.0f, 10.0f, 3.00f, 2.00f, 60.0f, 1.00f, 1.00f, 60000.0f, 15.0f, 1500.0f, 1500.0f, 15.0f, 0.3172f, 0.30f, 1.00f, 0.0f, 4, true, false, false},
    {"trautenberg_sport", 2470.0f, 0.150f, 0.300f, 199.0f, 600.0f, 4200.0f, 5600.0f, 47.0f, 10.0f, 2.00f, 3.00f, 60.0f, 1.00f, 1.00f, 75000.0f, 18.0f, 2000.0f, 2000.0f, 30.0f, 0.2990f, 0.20f, 1.00f, 0.0f, 4, false, false, false},
};

inline constexpr size_t kVehiclePhysicsDbCount = sizeof(kVehiclePhysicsDb) / sizeof(kVehiclePhysicsDb[0]);

} // namespace MafiaWheel::Game
