#pragma once
#include "BasicHeaders.h"
#include "Simulate_Type.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- spatial hash (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {

        static long long CellKey(int cx, int cy, int cz) {
            unsigned long long ux = (unsigned long long)(cx + CELL_BIAS);
            unsigned long long uy = (unsigned long long)(cy + CELL_BIAS);
            unsigned long long uz = (unsigned long long)(cz + CELL_BIAS);
            return (long long)((ux << 42) | (uy << 21) | uz);
        }
    }
}
#pragma warning(pop)