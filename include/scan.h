#ifndef IRIMAS_CORE_SCAN_H
#define IRIMAS_CORE_SCAN_H

#include <vector>


typedef struct {
float x,y;
}float2D;

typedef struct {
      int x,y;
}Var2D;

typedef struct {
  double Re,Im;
}nbCplx;

float2D update_rose(float rho, int nbHolo, float *theta);
void scan_rose(float rho, int nbHolo, std::vector<float2D> &Vout_table);
void scan_annular(float Vmax, float nb_circle, int nbHolo, std::vector<float2D> &Vout_table);
void scan_fermat(double Vmax, int nbHolo, std::vector<float2D> &Vout_table, Var2D dimHolo,
                 double shift = 0.0, double turn_deg = 0.0, int stride = 1);
void scan_random_cartesian(double Vmax, int nbHolo, std::vector<float2D> &Vout_table, Var2D dim);
float2D update_spiral(float rho, int nbHolo, float *theta);
void scan_spiralOS(double Vmax, int nbHolo, std::vector<float2D> &Vout_table, unsigned short int nbTurn);
void scan_spiral(double Vmax, int nbHolo, std::vector<float2D> &Vout_table, Var2D dim, unsigned short int nbTurn);
void scan_uniform3D(double Vmax, int nbHolo, std::vector<float2D> &Vout_table);
void scan_star(double Vmax, int nbHolo, int nbAxe,std::vector<float2D> &Vout_table);
#endif
