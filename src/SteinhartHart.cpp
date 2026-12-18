#include "SteinhartHart.h"

double shTemperature(double a, double b, double c, double resistance)
{
  double l = log(resistance);
  return 1 / (a + b * l + c * l * l * l) - 273.15;
}

double shResistance(double a, double b, double c, float temperature)
{
  double x = (1 / c) * (a - (1 / (temperature + 273.15)));
  double y = sqrt(pow(b / (3 * c), 3) + pow(x / 2, 2));
  return exp(cbrt(y - (x / 2)) - cbrt(y + (x / 2)));
}

// Modified Gram-Schmidt on the columns 1, ln(R), ln(R)^3: they are nearly collinear, normal equations would lose precision
bool shFit(const double *resistance, const float *temperature, uint8_t n, double &a, double &b, double &c)
{
  if (n < 3 || n > SH_FIT_MAX_POINTS)
    return false;
  double q[4][SH_FIT_MAX_POINTS]; // columns 1, L, L^3, then 1/T
  for (uint8_t i = 0; i < n; i++)
  {
    double l = log(resistance[i]);
    q[0][i] = 1;
    q[1][i] = l;
    q[2][i] = l * l * l;
    q[3][i] = 1 / (temperature[i] + 273.15);
  }
  double r[3][4] = {};
  for (uint8_t j = 0; j < 4; j++)
  {
    double before = 0; // column norm before removing the previous columns
    for (uint8_t i = 0; i < n; i++)
      before += q[j][i] * q[j][i];
    for (uint8_t k = 0; k < j && k < 3; k++)
    {
      double dot = 0;
      for (uint8_t i = 0; i < n; i++)
        dot += q[k][i] * q[j][i];
      r[k][j] = dot;
      for (uint8_t i = 0; i < n; i++)
        q[j][i] -= dot * q[k][i];
    }
    if (j == 3)
      break;
    double norm = 0;
    for (uint8_t i = 0; i < n; i++)
      norm += q[j][i] * q[j][i];
    // nothing left of the column (e.g. two points with the same resistance): no single solution
    if (!(norm > 1e-18 * before))
      return false;
    norm = sqrt(norm);
    r[j][j] = norm;
    for (uint8_t i = 0; i < n; i++)
      q[j][i] /= norm;
  }
  c = r[2][3] / r[2][2];
  b = (r[1][3] - r[1][2] * c) / r[1][1];
  a = (r[0][3] - r[0][1] * b - r[0][2] * c) / r[0][0];
  return isfinite(a) && isfinite(b) && isfinite(c);
}

bool shUsable(double a, double b, double c)
{
  double previous = INFINITY;
  for (int t = 0; t <= 65; t += 5)
  {
    double resistance = shResistance(a, b, c, t);
    if (!isfinite(resistance) || resistance <= 0 || resistance >= previous)
      return false;
    previous = resistance;
  }
  return true;
}
