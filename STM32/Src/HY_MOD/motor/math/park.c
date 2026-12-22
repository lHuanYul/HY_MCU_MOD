#include "HY_MOD/motor/math/park.h"
#ifdef HY_MOD_STM32_MOTOR

// D = Alpha * cos(theta) + Beta * sin(theta)
// Q = Beta * cos(theta) - Alpha * sin(theta)
inline void PARK_run(const ALPHA_BETA *ab, const SIN_COS *sc, DQ *dq)
{
    dq->D = (ab->Alpha * sc->Cos) + (ab->Beta  * sc->Sin);
    dq->Q = (ab->Beta  * sc->Cos) - (ab->Alpha * sc->Sin);
}

// Alpha = D * cos(theta) - Q * sin(theta)
// Beta  = D * sin(theta) + Q * cos(theta)
inline void IPARK_run(const DQ *dq, const SIN_COS *sc, ALPHA_BETA *ab)
{
    ab->Alpha = (dq->D * sc->Cos) - (dq->Q * sc->Sin);
    ab->Beta  = (dq->D * sc->Sin) + (dq->Q * sc->Cos);
}

#endif