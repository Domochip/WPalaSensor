#ifndef SteinhartHart_h
#define SteinhartHart_h

#include <math.h>
#include <stdint.h>

// Steinhart-Hart thermistor equation: 1/T = A + B ln(R) + C ln(R)^3, T in kelvin, R in ohms

// most points shFit takes
static constexpr uint8_t SH_FIT_MAX_POINTS = 7;

// temperature (°C) of the thermistor at resistance
double shTemperature(double a, double b, double c, double resistance);

// reverse function: resistance of the thermistor at temperature (°C), NaN or infinite with bad coefficients
double shResistance(double a, double b, double c, float temperature);

// least squares fit of the coefficients to n points (resistance, °C), 3 to SH_FIT_MAX_POINTS (exact with 3 points).
// false when the points give no single solution (e.g. two points with the same resistance)
bool shFit(const double *resistance, const float *temperature, uint8_t n, double &a, double &b, double &c);

// usable coefficients: from 0 to 65°C the resistance exists and decreases (no infinite, negative or folding curve)
bool shUsable(double a, double b, double c);

#endif
