#ifndef IRIMAS_FWD_SCAN_FUNCTIONS_H
#define IRIMAS_FWD_SCAN_FUNCTIONS_H
#include "../third_party/irimas-core/include/scan.h"
#include <functional>
#include <string>

bool scan_random_polar3D(double Vmax, int nbHolo, std::vector<float2D> &Vout_table, Var2D dim,
                         std::string& error, const std::function<bool()>& stop_requested);
#endif
