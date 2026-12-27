# Simulation model

The model compares relay strategies. It has not been calibrated with field measurements, so its absolute ranges are estimates.

## Radio

869.525 MHz, 22 dBm, SF11, 250 kHz, CR 4/5, 2 dBi antennas with 1 dB pigtail loss at each end, 6 dB noise figure (+2 dB in the city). Antennas are 0.5 m above the ground.

| Effect | Model | Basis |
| --- | --- | --- |
| Distance | Free space, then plane earth (40 dB per decade) with a minimum effective antenna height of 0.22 m | Two-ray theory, Bullington |
| Buildings, rubble, trucks, walls | Power through, over and around the box; edges use knife-edge diffraction | [ITU-R P.526](https://www.itu.int/rec/R-REC-P.526); penetration losses are assumptions |
| Hills | Knife-edge diffraction | ITU-R P.526 |
| Forest | Weissberger formula | Published formula, up to 400 m of foliage |
| Shadowing | Gaussian, σ = 5 dB (field 3 dB), correlated over 15 m | [Rademacher et al. 2021](https://arxiv.org/abs/2109.07768) measured σ = 9.9 dB without modelling buildings; ours are explicit, so σ is lower. Correlation is an assumption |
| Fading | Rician, K = 10 in line of sight, 3 otherwise; changes with time and every half wavelength driven | K and the time scale are assumptions |
| Packet success | Logistic curve around −17.5 dB at SF11 | SX1262 limit; the slope is an assumption |
| Collisions | Half duplex; a packet survives if it is 6 dB stronger | Assumption |

## Weather

| Condition | Effect in the model | Basis |
| --- | --- | --- |
| Rain in the air | 0.0007 dB/km at 40 mm/h: practically nothing | [ITU-R P.838-3](https://www.itu.int/rec/R-REC-P.838), 1 GHz row |
| Temperature | 0.10 dB less signal per °C | [Boano et al. 2018](https://www.scitepress.org/Papers/2018/66056/66056.pdf): 0.073–0.111 dB/°C |
| Cold | Up to 45 % less battery capacity | Assumption |
| Wet or snowy leaves | Foliage loss × 1.35 / × 1.25 | Assumption |
| Wet or snowy antenna | 1.5 dB / 1 dB | Assumption |
| Wet or snowy ground | More wheel slip | Assumption |
| Rain, snow, fog | Larger GPS error | Assumption |
| Wind | Moving leaves: fading changes faster | Assumption |
| Fog, lightning | No direct radio loss | Negligible at this frequency; fog limits sight only |

## Vehicles

Driving at 0.3 m/s, GPS error of about 5 m that changes slowly, heading error of a few degrees. The vehicle code is the code of `../algorithms`; only the radio, sensors and motors are simulated.

Battery: 47 Wh when full. RV2 draws 0.65 W, EV1 and EV3 1.0 W because of Wi-Fi, transmitting adds 0.45 W and driving 2.4 W (System Architecture 3.3; the motor current is an assumption there). Below 6.8 V a vehicle stops driving and keeps relaying. When the pack is empty the vehicle switches off and the relay is lost.

The operator places RV2 near the middle, at the first point where both links are clearly good. The city and forest maps have no usable direct link between EV1 and EV3; in the open field a weak direct link can exist.

## How much the assumptions matter

Delivered messages in %, fixed / documented / adaptive, 200 maps, truck after 10 minutes:

| Variant | City | Forest | Field |
| --- | --- | --- | --- |
| Standard | 88.6 / 84.4 / 94.5 | 48.3 / 85.0 / 90.9 | 78.1 / 94.5 / 96.4 |
| Shadowing correlated over 5 m | 59.9 / 75.8 / 80.4 | 47.7 / 81.5 / 83.3 | 76.5 / 93.6 / 95.4 |
| Shadowing correlated over 40 m | 61.3 / 73.2 / 75.1 | 45.2 / 81.3 / 83.1 | 76.6 / 94.0 / 95.7 |
| σ = 2 dB | 77.4 / 80.6 / 84.2 | 46.1 / 83.3 / 89.6 | 78.3 / 94.5 / 97.3 |
| σ = 8 dB | 88.2 / 85.0 / 96.2 | 54.4 / 85.1 / 91.8 | 80.2 / 90.6 / 98.0 |
| Retries as documented | 83.6 / 79.2 / 92.9 | 45.3 / 81.0 / 88.5 | 75.7 / 92.8 / 95.3 |

With the truck, the adaptive strategy has the highest mean in every variant. In the city the levels change a lot, and so does the order of the fixed and the documented strategy. City numbers should therefore not be read as a forecast.

## What to measure in CENG 408

1. RSSI and SNR over distance in an open field, to correct the distance model. At full power a link may stay good for kilometres, so tests on a campus may need a lower power or spreading factor.
2. The same place for 10 minutes without moving, to get the real speed and depth of fading. This decides how often RV2 searches without need.
3. SNR on a 1 m grid behind a parked vehicle, to check whether a few metres really help.
