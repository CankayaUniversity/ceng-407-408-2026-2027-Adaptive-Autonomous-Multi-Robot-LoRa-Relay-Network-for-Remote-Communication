#include "lrn_graph.h"
#include <math.h>

float lrn_lambda2(float a, float b, float c)
{
    float s = a + b + c;
    float d = s * s - 3 * (a * b + b * c + c * a);
    float l = s - sqrtf(d > 0 ? d : 0);
    return l > 0 ? l : 0;
}
