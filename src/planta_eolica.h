#ifndef PLANTA_EOLICA_H
#define PLANTA_EOLICA_H

/*
============================================================
  planta_eolica.h — Turbina Eolica Didatica 1.5 MW
  Versao 7.0 — C puro, testado no LabVIEW 2014 32 bits

  REGRAS CONFIRMADAS POR TESTE:
  1. Return type: void em todas as funcoes
  2. Entradas: Pass = Value (int e double por valor)
  3. Saidas:   Pass = Pointer to Value (int* e double*)
  4. Thread:   Run in UI thread (NUNCA Run in any thread)
  5. Ordem:    IDENTICA entre codigo C e parametros LabVIEW
  6. Compilar: gcc -m32 com arquivo .def
  7. Sem structs como parametros — confirmado que causa crash
============================================================
*/

#ifdef _WIN32
#define DLL_EXPORT __declspec(dllexport)
#else
#define DLL_EXPORT
#endif

/*
  inicializar_planta()
  ─────────────────────────────────────────────────────────
  Chame UMA UNICA VEZ antes do While Loop no LabVIEW.
  Coloque no Frame [0] da Flat Sequence.

  O que faz:
    - Zera RPM
    - Zera temperatura (volta para 25 graus C)
    - Zera estado (volta para Parada, sem cenario)
    - Inicializa os textos internos

  No LabVIEW:
    Return type : void
    Parameters  : nenhum (lista vazia)
    Thread      : Run in UI thread
*/
DLL_EXPORT void inicializar_planta(void);

/*
  resetar_planta()
  ─────────────────────────────────────────────────────────
  Zera tudo e volta ao estado 0.
  Chame quando o operador pressionar o botao RESET.
  Tambem e chamada internamente pelo parametro comando_reset.

  No LabVIEW:
    Return type : void
    Parameters  : nenhum (lista vazia)
    Thread      : Run in UI thread
*/
DLL_EXPORT void resetar_planta(void);

/*
  carregar_parametros_arquivo()
  ─────────────────────────────────────────────────────────
  Le um arquivo de texto (formato "chave=valor", uma por linha)
  com os parametros FIXOS da turbina (diametro, densidade do ar,
  limites de protecao, etc.) e passa a usar esses valores no
  lugar dos parametros correspondentes recebidos do LabVIEW em
  simular_planta(). Parametros dinamicos (vento, cenario,
  comandos, carga, freio, angulo de pa, falhas) nao sao afetados.

  Chame UMA VEZ, logo apos inicializar_planta() (Frame 0 da Flat
  Sequence), ou sempre que o operador apertar um botao de
  "recarregar parametros".

  Se o arquivo nao existir, a chamada retorna erro (1) e a
  simulacao continua normalmente usando os valores do LabVIEW,
  como se esta funcao nunca tivesse sido chamada.

  No LabVIEW:
    Return type : Numeric, Signed 32-bit Integer
    Parametro 1 (caminho_arquivo):
      Type          : String
      String Format : C String Pointer
    Thread      : Run in UI thread
*/
DLL_EXPORT int carregar_parametros_arquivo(const char* caminho_arquivo);

/*
  obter_status_parametros_arquivo()
  ─────────────────────────────────────────────────────────
  Retorna se o arquivo de parametros esta em uso (1) ou nao (0),
  e uma mensagem descrevendo o resultado da ultima chamada a
  carregar_parametros_arquivo() (quantos parametros foram
  aplicados, ou o motivo de uma falha).

  No LabVIEW:
    Return type : void
    Parametro 1 (carregado):
      Type : Signed 32-bit Integer, Pass: Pointer to Value
    Parametro 2 (mensagem):
      Type          : String, C String Pointer, Pass: Pointer to Value
      Minimum size  : 160
    Parametro 3 (tamanho_mensagem):
      Type : Signed 32-bit Integer, Pass: Value (use 160)
*/
DLL_EXPORT void obter_status_parametros_arquivo(int* carregado,
                                                  char* mensagem,
                                                  int tamanho_mensagem);

/*
  obter_parametros_ativos()
  ─────────────────────────────────────────────────────────
  Devolve os 19 parametros fixos ATUALMENTE EM USO (do arquivo,
  se carregado com sucesso, ou os valores padrao). Use para
  popular indicadores SOMENTE LEITURA no painel — o operador
  pode CONFERIR os valores em vigor, mas nao altera-los por
  ali. A unica forma de mudar esses parametros e editar o
  arquivo de texto e chamar carregar_parametros_arquivo() de
  novo.

  No LabVIEW:
    Return type : void
    Todos os 19 parametros:
      Type : Numeric, 8-byte Double, Pass: Pointer to Value
    Thread : Run in UI thread
*/
DLL_EXPORT void obter_parametros_ativos(
    double* diametro_rotor_m,
    double* densidade_ar,
    double* cp,
    double* eficiencia_gerador,
    double* inercia,
    double* atrito,
    double* limite_rpm,
    double* limite_temperatura,
    double* limite_corrente,
    double* limite_lambda,
    double* cut_in_ms,
    double* velocidade_nominal_ms,
    double* cut_out_ms,
    double* potencia_nominal_w,
    double* temperatura_ambiente,
    double* altura_medicao_m,
    double* altura_rotor_m,
    double* rugosidade_n,
    double* dt
);

/*
  obter_textos()
  ─────────────────────────────────────────────────────────
  Chame APOS simular_planta() a cada ciclo do loop.
  Retorna o nome do estado atual e a mensagem de status.

  IMPORTANTE: Minimum size e obrigatorio no LabVIEW.
  Sem ele o buffer nao e alocado e o texto fica em branco.

  No LabVIEW — parametro 1 (nome_estado):
    Type          : String
    String Format : C String Pointer
    Minimum size  : 64
    Conecte a     : String Indicator "Nome do Estado"

  No LabVIEW — parametro 2 (mensagem):
    Type          : String
    String Format : C String Pointer
    Minimum size  : 256
    Conecte a     : String Indicator "Mensagem"
*/
DLL_EXPORT void obter_textos(char* nome_estado, char* mensagem);

/*
  simular_planta()
  ─────────────────────────────────────────────────────────
  Funcao principal. Chame a cada ciclo do While Loop.
  Com Wait de 50ms no loop, use dt = 0.05.

  ATENCAO — ORDEM DOS PARAMETROS:
  A ordem no LabVIEW deve ser IDENTICA a ordem abaixo.
  Parametro fora de ordem = valores incorretos nas saidas.

  IMPORTANTE — MUDANCA DE ASSINATURA (versao com arquivo de
  parametros): os parametros "fixos" de projeto da turbina
  (diametro, densidade do ar, cp, eficiencia, inercia, atrito,
  limites de protecao, curva de potencia, altura, rugosidade)
  NAO fazem mais parte desta funcao. Eles agora vem do arquivo
  carregado por carregar_parametros_arquivo() (ou dos valores
  padrao, se nenhum arquivo foi carregado ainda). Use
  obter_parametros_ativos() para exibi-los, somente leitura,
  no painel.

  IMPORTANTE — DIRECAO DO VENTO E YAW: este modulo simula o
  AMBIENTE (velocidade e direcao do vento, cada um com sua
  propria turbulencia), mas NAO decide para onde apontar a
  nacele. Um controlador EXTERNO (ex: um CLP) deve ler
  out_direcao_vento_graus e, com sua propria logica de controle,
  decidir a posicao de yaw, devolvendo-a a cada ciclo em
  posicao_nacele_graus. Este modulo apenas calcula o efeito
  fisico do (des)alinhamento resultante na potencia capturada
  (fator cos^2 do erro de yaw), e devolve o erro calculado em
  out_erro_yaw_graus para uso no controle e na supervisao.

  ── ENTRADAS (14 parametros dinamicos) ──
  Type: Numeric
  Pass: Value
  Constant: desmarcado (exceto dt que pode ser marcado com 0.05)

  #  Nome                   Tipo C   Data type LabVIEW
  0  cenario                int      Signed 32-bit Integer  (0=parada/sem vento, 1..12=cenario FIXO, fica por tempo indeterminado)
  1  iniciar_sequencia      int      Signed 32-bit Integer  (1=MODO SEQUENCIA: passa por S1..S12, 20 s cada, em loop; mantenha em 1)
  2  comando_reset          int      Signed 32-bit Integer
  3  vento_medido_ms        double   8-byte Double
  4  direcao_vento_graus    double   8-byte Double  (0-360, 0=Norte)
  5  posicao_nacele_graus   double   8-byte Double  (0-360, vinda do CLP externo)
  6  angulo_pa_graus        double   8-byte Double
  7  carga_pu               double   8-byte Double
  8  freio_pu               double   8-byte Double
  9  falha_sensor_vento     int      Signed 32-bit Integer
  10 falha_sensor_rpm       int      Signed 32-bit Integer
  11 falha_freio            int      Signed 32-bit Integer
  12 falha_gerador          int      Signed 32-bit Integer
  13 dt                     double   8-byte Double

  ── SAIDAS (37 parametros) ──
  Type: Numeric
  Pass: Pointer to Value
  Conecte cada terminal ao seu Numeric Indicator correspondente.

  #  Nome                          Tipo C    Data type LabVIEW
  14 out_estado_atual              int*      Signed 32-bit Integer
  15 out_tempo_no_estado_s         double*   8-byte Double
  16 out_tempo_restante_s          double*   8-byte Double
  17 out_vento_rotor_ms            double*   8-byte Double
  18 out_direcao_vento_graus       double*   8-byte Double  (vento medido, com ruido)
  19 out_erro_yaw_graus            double*   8-byte Double  (-180 a +180)
  20 out_area_rotor_m2             double*   8-byte Double
  21 out_potencia_vento_w          double*   8-byte Double
  22 out_potencia_mecanica_w       double*   8-byte Double
  23 out_potencia_eletrica_w       double*   8-byte Double
  24 out_rpm                       double*   8-byte Double
  25 out_omega_rad_s               double*   8-byte Double
  26 out_torque_aerodinamico_nm    double*   8-byte Double
  27 out_torque_carga_nm           double*   8-byte Double
  28 out_torque_freio_nm           double*   8-byte Double
  29 out_velocidade_ponta_pa_ms    double*   8-byte Double
  30 out_lambda                    double*   8-byte Double
  31 out_tensao_v                  double*   8-byte Double
  32 out_corrente_a                double*   8-byte Double
  33 out_temperatura_c             double*   8-byte Double
  34 out_vento_rampa_interno_ms    double*   8-byte Double
  35 out_dt_ultimo_s               double*   8-byte Double
  36 out_alarme_vento_baixo        int*      Signed 32-bit Integer
  37 out_alarme_cut_out            int*      Signed 32-bit Integer
  38 out_alarme_sobrevelocidade    int*      Signed 32-bit Integer
  39 out_alarme_ponta_pa_alta      int*      Signed 32-bit Integer
  40 out_alarme_sobrecarga         int*      Signed 32-bit Integer
  41 out_alarme_temperatura        int*      Signed 32-bit Integer
  42 out_alarme_freio_falhou       int*      Signed 32-bit Integer
  43 out_alarme_sensor             int*      Signed 32-bit Integer
  44 out_alarme_gerador            int*      Signed 32-bit Integer
  45 out_alarme_operacao_insegura  int*      Signed 32-bit Integer
  46 out_alarme_parametro_invalido int*      Signed 32-bit Integer
  47 out_angulo_pa_real_graus      double*   8-byte Double
       (angulo REAL da pa, 0-90. Vai ate o comando (angulo_pa_graus)
        a 4 graus/s. Em S11 fica parada no angulo em que estava.)
  48 out_posicao_nacele_real_graus double*   8-byte Double
       (posicao REAL da nacele, 0-360. Gira ate o comando a 1.5 graus/s,
        pelo caminho mais curto.)
  49 out_carga_real_pu             double*   8-byte Double
       (carga REAL aplicada, 0-1.5 pu. Vai ao comando a 0.5 pu/s.)
  50 out_freio_real_pu             double*   8-byte Double
       (freio REAL aplicado, 0-1 pu. Vai ao comando a 1 pu/s.)
  Nenhum comando do Controlador (pa, nacele, carga, freio) e aplicado de
  uma vez: todos passam por um atuador com taxa maxima (constantes
  TAXA_*_ no planta_eolica.c).
*/
DLL_EXPORT void simular_planta(
    /* ── ENTRADAS DINAMICAS — Pass: Value ──────────────── */
    int    cenario,
    int    iniciar_sequencia,
    int    comando_reset,
    double vento_medido_ms,
    double direcao_vento_graus,
    double posicao_nacele_graus,
    double angulo_pa_graus,
    double carga_pu,
    double freio_pu,
    int    falha_sensor_vento,
    int    falha_sensor_rpm,
    int    falha_freio,
    int    falha_gerador,
    double dt,
    /* ── SAIDAS — Pass: Pointer to Value ───────────────── */
    int*    out_estado_atual,
    double* out_tempo_no_estado_s,
    double* out_tempo_restante_s,
    double* out_vento_rotor_ms,
    double* out_direcao_vento_graus,
    double* out_erro_yaw_graus,
    double* out_area_rotor_m2,
    double* out_potencia_vento_w,
    double* out_potencia_mecanica_w,
    double* out_potencia_eletrica_w,
    double* out_rpm,
    double* out_omega_rad_s,
    double* out_torque_aerodinamico_nm,
    double* out_torque_carga_nm,
    double* out_torque_freio_nm,
    double* out_velocidade_ponta_pa_ms,
    double* out_lambda,
    double* out_tensao_v,
    double* out_corrente_a,
    double* out_temperatura_c,
    double* out_vento_rampa_interno_ms,
    double* out_dt_ultimo_s,
    int*    out_alarme_vento_baixo,
    int*    out_alarme_cut_out,
    int*    out_alarme_sobrevelocidade,
    int*    out_alarme_ponta_pa_alta,
    int*    out_alarme_sobrecarga,
    int*    out_alarme_temperatura,
    int*    out_alarme_freio_falhou,
    int*    out_alarme_sensor,
    int*    out_alarme_gerador,
    int*    out_alarme_operacao_insegura,
    int*    out_alarme_parametro_invalido,
    double* out_angulo_pa_real_graus,
    double* out_posicao_nacele_real_graus,
    double* out_carga_real_pu,
    double* out_freio_real_pu
);

#endif /* PLANTA_EOLICA_H */
