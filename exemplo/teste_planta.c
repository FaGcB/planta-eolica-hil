/* Teste no PC (sem LabVIEW): roda um cenario e imprime CSV em stdout.
   Uso: ./teste_planta [cenario] [duracao_s]      (padrao: 2 e 60 s) */
#include <stdio.h>
#include <stdlib.h>
#include "../src/planta_eolica.h"

int main(int argc, char **argv)
{
    int cen = argc > 1 ? atoi(argv[1]) : 2;
    double dur = argc > 2 ? atof(argv[2]) : 60.0;
    double dt = 0.05, t;
    int estado, a_vb, a_co, a_sv, a_pa, a_sc, a_te, a_ff, a_se, a_ge, a_oi, a_pi;
    double tn, tr, vr, dv, ey, ar, pv, pm, pe, rpm, om, ta, tc, tf, vp, lam, v, i, temp, vri, dtu;
    double pa_r, nac_r, car_r, fre_r;
    double nacele = 180.0, pa = 0.0, carga = 0.0, freio = 0.0;

    inicializar_planta();
    printf("t_s,estado,vento_rotor_ms,rpm,pot_eletrica_w,tensao_v,corrente_a,temp_c\n");
    for (t = 0.0; t < dur; t += dt) {
        simular_planta(cen, 0, 0, 0.0, 180.0, nacele, pa, carga, freio,
                       0, 0, 0, 0, dt,
                       &estado, &tn, &tr, &vr, &dv, &ey, &ar, &pv, &pm, &pe,
                       &rpm, &om, &ta, &tc, &tf, &vp, &lam, &v, &i, &temp, &vri, &dtu,
                       &a_vb, &a_co, &a_sv, &a_pa, &a_sc, &a_te, &a_ff, &a_se, &a_ge, &a_oi, &a_pi,
                       &pa_r, &nac_r, &car_r, &fre_r);
        if (((int)(t / dt)) % 20 == 0)
            printf("%.2f,%d,%.2f,%.1f,%.0f,%.1f,%.1f,%.1f\n", t, estado, vr, rpm, pe, v, i, temp);
    }
    return 0;
}
