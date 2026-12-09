/*
============================================================
  planta_eolica.c — Simulacao de Turbina Eolica 1.5 MW
  Versao 7.0 — C puro, sem structs

  Compilar no Windows (na pasta do projeto):
    gcc -std=c99 -O2 -m32 -shared -static-libgcc
        -o planta_eolica.dll planta_eolica.c planta_eolica.def -lm

  Verificar funcoes exportadas:
    objdump -p planta_eolica.dll | findstr "inicializar simular obter resetar"
============================================================
*/

#include "planta_eolica.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Relacao de transmissao entre o eixo do gerador e o eixo do rotor.
   rpm_atual representa o RPM do GERADOR (lado rapido da caixa de
   engrenagens). Para grandezas fisicas do ROTOR (velocidade de ponta
   de pa, lambda), e necessario dividir por essa relacao. */
#define RELACAO_TRANSMISSAO 75.0

/* Coeficiente de torque maximo do rotor (Cq = Cp/lambda). Em baixa
   rotacao a formula T = P/omega divergiria (torque infinito com o
   rotor parado); o torque aerodinamico real e limitado por
   T_rotor <= 0,5*rho*A*R*v^2*Cq_max (Cq_max ~ 0,12 numa turbina
   de 3 pas). Sem este limite o rotor ia de 0 a milhares de rpm em
   poucos decimos de segundo e nenhum controlador conseguia partir. */
#define CQ_MAX 0.12

/* Cp maximo da curva de Heier (beta = 0, lambda ~ 8,1). Usado para
   escalar a curva: no modelo 1 o parametro "cp" do arquivo passa a ser
   o Cp MAXIMO da turbina, e a curva inteira e multiplicada por
   cp / CP_MAX_HEIER. Com cp = 0,4 o pico da curva fica em 0,4. */
#define CP_MAX_HEIER 0.48

/* lambda minimo usado no calculo de Cp e Cq: evita 0/0 com o rotor
   parado. Com lambda -> 0 o torque e limitado por CQ_MAX. */
#define LAMBDA_MIN 0.05

/* Velocidade de giro da direcao do vento no cenario S2 (graus por segundo).
   Mantenha abaixo da taxa da nacele (TAXA_NACELE_GRAUS_S) para o controlador
   conseguir acompanhar. */
#define TAXA_GIRO_VENTO_S2 1.0

/* Cenario S2 — direcao do vento em ESTADOS (patamares):
   1) fica S2_TEMPO_PATAMAR_S segundos em 180 graus, variando +-S2_VARIACAO_GRAUS;
   2) gira ate o lado OPOSTO (360 = 0 graus) a TAXA_GIRO_VENTO_S2 graus/s;
   3) fica S2_TEMPO_PATAMAR_S segundos em 0/360 graus, variando +-S2_VARIACAO_GRAUS;
   4) volta ate 180 graus girando no sentido contrario;
   e o ciclo se repete. A variacao e uma senoide de periodo S2_PERIODO_VARIACAO_S. */
#define S2_TEMPO_PATAMAR_S    120.0
#define S2_VARIACAO_GRAUS      20.0
#define S2_PERIODO_VARIACAO_S  60.0

/* Ponto nominal do gerador (lado rapido): 1500 rpm. A carga em 1,0 pu
   nessa rotacao absorve exatamente a potencia nominal do gerador. */
#define RPM_NOM_GER 1500.0

/* Tensao do gerador por rpm: 1500 rpm -> 690 V (classe de baixa
   tensao de turbinas de 1,5 MW). */
#define K_TENSAO 0.46

/* ATUADORES: nenhum comando do Controlador e aplicado de uma vez.
   Pa, nacele, carga e freio andam em direcao ao valor comandado a uma
   velocidade maxima (taxa) e so entao chegam na fisica. Para deixar
   mais rapido ou mais lento, altere estas constantes e recompile. */
#define TAXA_PA_GRAUS_S      4.0   /* pa:     graus por segundo   */
#define TAXA_NACELE_GRAUS_S  1.5   /* nacele: graus por segundo   */
#define TAXA_CARGA_PU_S      0.5   /* carga:  pu por segundo      */
#define TAXA_FREIO_PU_S      1.0   /* freio:  pu por segundo      */

/* Coeficiente de aquecimento por efeito Joule (I^2 * K_AQUECIMENTO).
   Recalibrado para a escala real de corrente produzida pelo modelo
   eletrico (milhares de amperes, compativel com um gerador de 1.5 MW
   em baixa tensao — ordem de grandeza real de turbinas eolicas
   comerciais). O valor antigo (0.0008) foi calibrado supondo
   correntes de dezenas de amperes e causava disparo termico
   instantaneo (crescimento de centenas de graus por segundo) assim
   que a corrente real (~500 a ~2600 A) era usada.
   Calibracao: em operacao nominal continua (I=2593A, carga=100%),
   a temperatura de regime fica ~45C acima do ambiente (~70C total),
   com margem de seguranca abaixo do limite padrao de 80C. */
#define K_AQUECIMENTO_JOULE 1.413e-7

/* Constante de tempo do FILTRO DE EXIBICAO (nao confundir com a
   fisica da planta). A simulacao pode rodar a cada 10-50ms, rapido
   demais para um numero legivel num indicador do LabVIEW -- ainda
   mais agora que o vento tem ruido (turbulencia + picos de sensor),
   que se propaga para potencia, corrente, lambda, etc., fazendo
   esses valores tremularem a cada ciclo se exibidos crus.
   Este filtro (media movel exponencial) suaviza APENAS os valores
   GRAVADOS NAS SAIDAS -- a fisica interna (integracao de RPM e
   temperatura) continua usando os valores instantaneos corretos,
   sem filtro, para nao distorcer a dinamica real da planta.
   out_vento_rotor_ms e out_area_rotor_m2 sao deixados SEM filtro de
   proposito, pois out_vento_rotor_ms e o sinal que deve mostrar o
   ruido cru (ver observacao no codigo do PASSO 13). */
#define TAU_DISPLAY 0.5

static double media_pvento    = 0.0;
static double media_pmec      = 0.0;
static double media_pele      = 0.0;
static double media_rpm_disp  = 0.0;
static double media_omega     = 0.0;
static double media_taero     = 0.0;
static double media_tcarga    = 0.0;
static double media_tfreio    = 0.0;
static double media_vponta    = 0.0;
static double media_lambda    = 0.0;
static double media_tensao    = 0.0;
static double media_corrente  = 0.0;
static double media_temp_disp = 25.0;
static double pa_atual        = 0.0;   /* angulo REAL da pa (graus), 0-90 */
static double carga_atual     = 0.0;   /* carga REAL aplicada (pu) */
static double freio_atual     = 0.0;   /* freio REAL aplicado (pu) */
static double nac_atual       = 180.0; /* posicao REAL da nacele (graus) */
static int    nac_inicializada = 0;    /* 0 = na proxima chamada a nacele assume o comando */

/* Filtro de media movel exponencial (EMA). "estado" e a media
   acumulada ate agora (persistida entre chamadas); "valor_novo" e a
   leitura instantanea deste ciclo. alpha e calculado a partir de dt
   e da constante de tempo TAU_DISPLAY, entao o filtro se comporta
   igual independente do dt usado no LabVIEW (10ms, 50ms, etc). */
static double suavizar(double *estado, double valor_novo, double dt) {
    double alpha = dt / (TAU_DISPLAY + dt);
    *estado += alpha * (valor_novo - *estado);
    return *estado;
}

/* ===========================================================
   VARIAVEIS ESTATICAS INTERNAS
   "static" = privadas a este arquivo, o LabVIEW nao as acessa
   =========================================================== */
static double rpm_atual         = 0.0;   /* RPM atual do rotor */
static double temperatura_atual = 25.0;  /* temperatura do gerador em C */
static int    estado_atual      = 0;     /* indice do estado (0=Idle) */
static double tempo_no_estado   = 0.0;   /* segundos no estado atual */
static double vento_rampa       = 0.0;   /* vento do cenario 8 (rampa) */
static int    seq_ativa         = 0;     /* 1 = modo sequencia (passa por todos os cenarios) */
static int    cenario_anterior  = -1;    /* ultimo valor de "cenario" recebido do
                                             LabVIEW — usado para detectar quando o
                                             OPERADOR muda o cenario, distinguindo
                                             isso de uma transicao automatica interna
                                             (por timeout) mudando estado_atual sozinho */
static double ruido_direcao_vento = 0.0; /* estado do ruido de turbulencia da
                                             DIRECAO do vento (Ornstein-Uhlenbeck,
                                             igual ao ruido de velocidade) */

static double ruido_vento     = 0.0;  /* estado da turbulencia de velocidade (O-U) */
static int    ruido_semeado   = 0;    /* 0 = semear o gerador aleatorio na proxima chamada */

/* Textos internos — lidos por obter_textos() */
static char g_nome[64]  = "Parada - sem cenario";
static char g_msg[256]  = "Sistema nao inicializado.";

/* ===========================================================
   TABELA DE ESTADOS
   Struct interna — nunca exportada, nunca passada como parametro
   =========================================================== */
/* Duracao de cada cenario no MODO SEQUENCIA (iniciar_sequencia = 1).
   No MODO FIXO (cenario escolhido, iniciar_sequencia = 0) o cenario
   fica ativo por tempo indeterminado. */
#define DURACAO_CENARIO_S 20.0
#define N_CENARIOS        12

static const char* const EST[] = {
    /* 0 */ "Parada - sem cenario",
    /* 1 */ "S1 - vento fraco",
    /* 2 */ "S2 - vento medio",
    /* 3 */ "S3 - vento forte",
    /* 4 */ "S4 - rajada perigosa",
    /* 5 */ "S5 - falha no freio",
    /* 6 */ "S6 - sobrecarga eletrica",
    /* 7 */ "S7 - falha sensor vento",
    /* 8 */ "S8 - rampa de vento",
    /* 9 */ "S9 - gerador falho",
    /*10 */ "S10 - temp ambiente alta",
    /*11 */ "S11 - pa travada no angulo atual",
    /*12 */ "S12 - vento em degraus",
};
static const int N_EST = (int)(sizeof(EST)/sizeof(EST[0]));

/* ===========================================================
   UTILITARIOS INTERNOS — todos "static", nao exportados
   =========================================================== */

/* limita valor entre minimo e maximo */
static double clamp(double v, double mn, double mx) {
    return v < mn ? mn : (v > mx ? mx : v);
}

/* maximo e minimo entre dois doubles */
static double dmax(double a, double b) { return a > b ? a : b; }
static double dmin(double a, double b) { return a < b ? a : b; }

/*
  Lei de potencia para correcao de vento na altura do rotor:
    v_rotor = v_medicao * (h_rotor / h_medicao) ^ n
  onde n e o expoente de rugosidade do terreno
*/
static double vento_altura(double vo, double ho, double h, double n) {
    if (ho <= 0.0) ho = 10.0;
    if (h  <= 0.0) h  = ho;
    if (n  <= 0.0) n  = 0.14;
    return vo * pow(h / ho, n);
}

/*
  Coeficiente de potencia Cp(lambda, beta) -- aproximacao de Heier
  (a mesma do bloco "Wind Turbine" do Simulink):
    1/lambda_i = 1/(lambda + 0,08*beta) - 0,035/(beta^3 + 1)
    Cp = 0,5176*(116/lambda_i - 0,4*beta - 5)*exp(-21/lambda_i) + 0,0068*lambda
  lambda = velocidade de ponta / vento (lado do ROTOR); beta em graus.
  Maximo ~0,48 em lambda ~8,1 com beta = 0.
  Cuidados:
    - longe do otimo a formula da valores negativos: limitado em 0;
    - com lambda grande e beta pequeno 1/lambda_i fica <= 0 e a
      exponencial explode: nessa regiao o rotor ja esta alem da
      velocidade de disparo, Cp = 0;
    - limitado ao limite de Betz (0,593).
*/
static double cp_heier(double lam, double beta) {
    double x, inv_li, li, c;
    if (beta < 0.0) beta = 0.0;
    x = lam + 0.08 * beta;
    if (x < 1e-3) return 0.0;
    inv_li = 1.0 / x - 0.035 / (beta * beta * beta + 1.0);
    if (inv_li <= 0.0) return 0.0;
    li = 1.0 / inv_li;
    c = 0.5176 * (116.0 / li - 0.4 * beta - 5.0) * exp(-21.0 / li) + 0.0068 * lam;
    return clamp(c, 0.0, 0.593);
}

/* Area varrida pelo rotor: A = pi * (D/2)^2 */
static double calc_area(double d) {
    return M_PI * (d / 2.0) * (d / 2.0);
}

/*
  Potencia cinetica do vento: P = 0.5 * rho * A * v^3
  rho = densidade do ar, A = area do rotor, v = velocidade
*/
static double calc_p_vento(double rho, double a, double v) {
    return 0.5 * rho * a * v * v * v;
}

/* ===========================================================
   CENARIOS AUTOMATICOS
   Modifica os parametros de entrada de acordo com o cenario.
   Recebe ponteiros para as variaveis locais de simular_planta.
   =========================================================== */
/* Direcao do vento do cenario S2 (graus, 0 a 360) em funcao do tempo t (s).
   Devolve a direcao BASE do estado atual mais a variacao senoidal. */
static double direcao_s2(double t)
{
    double mov, ciclo, u, base, var;
    mov   = 180.0 / TAXA_GIRO_VENTO_S2;           /* tempo de cada giro de 180 graus */
    ciclo = 2.0 * (S2_TEMPO_PATAMAR_S + mov);     /* patamar + giro + patamar + giro */
    u     = fmod(t, ciclo);                       /* instante dentro do ciclo atual   */
    if (u < S2_TEMPO_PATAMAR_S) {
        base = 180.0;                                              /* estado 1: parado em 180 */
    } else if (u < S2_TEMPO_PATAMAR_S + mov) {
        base = 180.0 + TAXA_GIRO_VENTO_S2 * (u - S2_TEMPO_PATAMAR_S);   /* estado 2: 180 -> 360 */
    } else if (u < 2.0 * S2_TEMPO_PATAMAR_S + mov) {
        base = 360.0;                                              /* estado 3: parado em 0/360 */
    } else {
        base = 360.0 - TAXA_GIRO_VENTO_S2 * (u - (2.0 * S2_TEMPO_PATAMAR_S + mov)); /* estado 4: 360 -> 180 */
    }
    var = S2_VARIACAO_GRAUS * sin(2.0 * M_PI * t / S2_PERIODO_VARIACAO_S);
    return fmod(base + var + 360.0, 360.0);
}

static void aplicar_cenario(
    int    c,
    double dt,
    double* vento,
    double* dir,
    double* carga,
    double* freio,
    double* ang,
    double* tamb,
    int*    fsv,
    int*    ffreio,
    int*    fger)
{
    /* O CENARIO GERA O AMBIENTE: velocidade e DIRECAO do vento,
       temperatura ambiente e falhas fisicas. O CONTROLADOR externo
       (via entradas do cRIO) comanda pa, carga, freio e nacele.
       Este codigo NAO faz cut-in nem cut-out: quem liga/desliga a
       turbina e o controlador.
       Excecoes (falhas/perturbacoes fisicas, nao comando):
         S5  freio responde so 15%
         S6  demanda de carga da rede fixada em 130%
         S11 pa travada mecanicamente no angulo real em que estava
       A direcao do vento e gerada aqui (0-360, 0=Norte) e exposta em
       out_direcao_vento_graus. Base em 180 para evitar o salto
       0/360 na leitura do controlador. */
    double t = tempo_no_estado;
    (void)freio; (void)ang;
    switch (c) {
        /* S1 — vento fraco */
        case 1: *vento=3.0;  *dir=180.0; break;

        /* S2 — vento medio, direcao em estados: 180 (com variacao) -> gira
           ate 0/360 -> fica la (com variacao) -> volta. Ver direcao_s2(). */
        case 2: *vento=8.0;  *dir=direcao_s2(t); break;

        /* S3 — vento forte, direcao salta 45 graus aos 10 s */
        case 3: *vento=15.0; *dir=(t < 10.0) ? 180.0 : 225.0; break;

        /* S4 — rajada de 25 m/s, direcao gira 90 graus em 20 s */
        case 4: *vento=25.0; *dir=180.0 + dmin(90.0, 4.5*t); break;

        /* S5 — falha no freio */
        case 5: *vento=18.0; *dir=180.0; *ffreio=1; break;

        /* S6 — sobrecarga: demanda de carga 130% imposta pela rede */
        case 6: *vento=10.0; *dir=180.0; *carga=1.30; break;

        /* S7 — falha do sensor de vento (sinal de vento zerado) */
        case 7: *vento=10.0; *dir=180.0; *fsv=1; break;

        /* S8 — rampa: vento 2 -> 12 m/s (0,5 m/s por s), direcao deriva 150 -> 210 */
        case 8:
            if (vento_rampa < 2.0) vento_rampa = 2.0;
            vento_rampa += 0.5 * dt;
            if (vento_rampa > 12.0) vento_rampa = 12.0;
            *vento=vento_rampa;
            *dir=150.0 + dmin(60.0, 3.0*t);
            break;

        /* S9 — gerador falho: potencia eletrica cai para 10% */
        case 9: *vento=14.0; *dir=200.0; *fger=1; break;

        /* S10 — temperatura ambiente alta */
        case 10: *vento=10.0; *dir=160.0; *tamb=45.0; break;

        /* S11 — pa travada no angulo atual; direcao salta 30 graus aos 10 s */
        case 11: *vento=16.0; *dir=(t < 10.0) ? 180.0 : 210.0; break;

        /* S12 — vento em degraus (repete a cada 20 s): 3, 8, 15 e 22 m/s,
           com a direcao mudando junto: 180, 200, 230 e 260 graus */
        case 12: {
            double tc = fmod(t, 20.0);
            if      (tc <  5.0) { *vento= 3.0; *dir=180.0; }
            else if (tc < 10.0) { *vento= 8.0; *dir=200.0; }
            else if (tc < 15.0) { *vento=15.0; *dir=230.0; }
            else                { *vento=22.0; *dir=260.0; }
            break;
        }
        default: break;
    }
}

/* ===========================================================
   FUNCOES EXPORTADAS
   =========================================================== */

/* ===========================================================
   PARAMETROS FIXOS (carregados de arquivo — ver secao mais
   abaixo, "LEITURA DE PARAMETROS FIXOS A PARTIR DE ARQUIVO")
   Struct interna — nunca exportada, nunca passada como parametro
   =========================================================== */
typedef struct {
    double diametro_rotor_m;
    double densidade_ar;
    double cp;
    double eficiencia_gerador;
    double inercia;
    double atrito;
    double limite_rpm;
    double limite_temperatura;
    double limite_corrente;
    double limite_lambda;
    double cut_in_ms;
    double velocidade_nominal_ms;
    double cut_out_ms;
    double potencia_nominal_w;
    double temperatura_ambiente;
    double altura_medicao_m;
    double altura_rotor_m;
    double rugosidade_n;
    double dt;
    double modelo_cp; /* 0 = Cp constante (modelo do TCC); 1 = Cp(lambda, beta) de Heier */
    double semente;   /* semente do ruido: 0 = muda a cada execucao (relogio);
                         > 0 = sequencia fixa, ensaio repetivel */
} ParametrosFixos;

static ParametrosFixos param_arquivo;
static int  parametros_de_arquivo_carregados = 0;
static char ultimo_status_arquivo[160] = "Nenhum arquivo carregado ainda.";

/* Aplica os valores padrao (os mesmos ja usados historicamente no
   codigo) na struct de parametros fixos. Chamada tanto na
   inicializacao da planta (garantindo que obter_parametros_ativos()
   sempre devolva algo valido, mesmo sem nenhum arquivo carregado)
   quanto no inicio de carregar_parametros_arquivo() (para que
   qualquer chave ausente no arquivo mantenha o padrao). */
static void aplicar_defaults(ParametrosFixos* p) {
    p->diametro_rotor_m      = 77.0;
    p->densidade_ar          = 1.2256;
    p->cp                    = 0.4;
    p->eficiencia_gerador    = 0.92;
    p->inercia               = 500.0;
    p->atrito                = 2.0;
    p->limite_rpm            = 1800.0;
    p->limite_temperatura    = 80.0;
    p->limite_corrente       = 3000.0;
    p->limite_lambda         = 10.0;
    p->cut_in_ms             = 3.0;
    p->velocidade_nominal_ms = 12.0;
    p->cut_out_ms            = 25.0;
    p->potencia_nominal_w    = 1500000.0;
    p->temperatura_ambiente  = 25.0;
    p->altura_medicao_m      = 10.0;
    p->altura_rotor_m        = 80.0;
    p->rugosidade_n          = 0.14;
    p->dt                    = 0.05;
    p->modelo_cp             = 1.0;
    p->semente               = 0.0;
}

DLL_EXPORT void inicializar_planta(void) {
    rpm_atual         = 0.0;
    temperatura_atual = 25.0;
    estado_atual      = 0;
    tempo_no_estado   = 0.0;
    vento_rampa       = 0.0;
    cenario_anterior  = -1;
    seq_ativa         = 0;
    ruido_direcao_vento = 0.0;
    ruido_vento         = 0.0;
    ruido_semeado       = 0;   /* com semente fixa, cada reset repete a mesma sequencia */
    media_pvento = 0.0; media_pmec = 0.0; media_pele = 0.0;
    media_rpm_disp = 0.0; media_omega = 0.0;
    media_taero = 0.0; media_tcarga = 0.0; media_tfreio = 0.0;
    media_vponta = 0.0; media_lambda = 0.0;
    media_tensao = 0.0; media_corrente = 0.0; media_temp_disp = 25.0;
    pa_atual = 0.0; carga_atual = 0.0; freio_atual = 0.0; nac_inicializada = 0;
    snprintf(g_nome, 64,  "%s", EST[0]);
    snprintf(g_msg,  256, "Planta inicializada. Aguardando comando.");

    /* Garante que os parametros "ativos" ja existam com valores
       validos (os padroes) mesmo antes de qualquer chamada a
       carregar_parametros_arquivo() -- assim obter_parametros_ativos()
       sempre tem algo sensato para mostrar na interface. */
    aplicar_defaults(&param_arquivo);
}

DLL_EXPORT void resetar_planta(void) {
    rpm_atual         = 0.0;
    temperatura_atual = 25.0;
    estado_atual      = 0;
    tempo_no_estado   = 0.0;
    vento_rampa       = 0.0;
    cenario_anterior  = -1;
    seq_ativa         = 0;
    ruido_direcao_vento = 0.0;
    ruido_vento         = 0.0;
    ruido_semeado       = 0;   /* com semente fixa, cada reset repete a mesma sequencia */
    media_pvento = 0.0; media_pmec = 0.0; media_pele = 0.0;
    media_rpm_disp = 0.0; media_omega = 0.0;
    media_taero = 0.0; media_tcarga = 0.0; media_tfreio = 0.0;
    media_vponta = 0.0; media_lambda = 0.0;
    media_tensao = 0.0; media_corrente = 0.0; media_temp_disp = 25.0;
    pa_atual = 0.0; carga_atual = 0.0; freio_atual = 0.0; nac_inicializada = 0;
    snprintf(g_nome, 64,  "%s", EST[0]);
    snprintf(g_msg,  256, "Planta resetada.");
}

DLL_EXPORT void obter_textos(char* nome_estado, char* mensagem) {
    /* Verifica ponteiro antes de escrever — protecao contra NULL */
    if (nome_estado) snprintf(nome_estado, 64,  "%s", g_nome);
    if (mensagem)    snprintf(mensagem,    256, "%s", g_msg);
}

/*
============================================================
  LEITURA DE PARAMETROS FIXOS A PARTIR DE ARQUIVO DE TEXTO
  ─────────────────────────────────────────────────────────
  Permite fixar os parametros "de projeto" da turbina (que
  raramente mudam durante os testes: diametro, densidade do
  ar, limites de protecao, etc.) num arquivo texto simples,
  no formato "chave=valor", uma linha por parametro.

  Isso evita precisar reconfigurar manualmente cada slider no
  painel do LabVIEW toda vez que um parametro fixo precisa
  mudar — basta editar o arquivo e chamar novamente
  carregar_parametros_arquivo().

  Formato aceito no arquivo (uma chave por linha):
      diametro_rotor_m=77.0
      densidade_ar=1.2256
      cp=0.4
      ...
  Linhas em branco e linhas comecando com '#' sao ignoradas
  (comentarios). Chaves desconhecidas sao ignoradas sem erro.

  Parametros DINAMICOS (mudam a cada ciclo de operacao, como
  vento_medido_ms, comando_reset, cenario, carga_pu, freio_pu,
  angulo_pa_graus e as falhas simuladas) NAO fazem parte deste
  arquivo — continuam vindo do LabVIEW normalmente a cada
  chamada de simular_planta().
============================================================
*/

/* Remove espacos/tabs/quebras de linha nas pontas de uma string, em lugar */
static void aparar_espacos(char *s) {
    char *ini = s;
    size_t len;
    while (*ini == ' ' || *ini == '\t') ini++;
    if (ini != s) memmove(s, ini, strlen(ini) + 1);
    len = strlen(s);
    while (len > 0 && (s[len-1] == '\n' || s[len-1] == '\r' ||
                       s[len-1] == ' '  || s[len-1] == '\t')) {
        s[--len] = '\0';
    }
}

/* Aplica um par chave/valor lido do arquivo na struct de parametros.
   Retorna 1 se a chave foi reconhecida, 0 se era uma chave desconhecida
   (nesse caso a linha e apenas ignorada, sem gerar erro). */
static int aplicar_chave(ParametrosFixos* p, const char* chave, double valor) {
    if      (strcmp(chave, "diametro_rotor_m")       == 0) p->diametro_rotor_m       = valor;
    else if (strcmp(chave, "densidade_ar")           == 0) p->densidade_ar           = valor;
    else if (strcmp(chave, "cp")                     == 0) p->cp                     = valor;
    else if (strcmp(chave, "eficiencia_gerador")     == 0) p->eficiencia_gerador     = valor;
    else if (strcmp(chave, "inercia")                == 0) p->inercia                = valor;
    else if (strcmp(chave, "atrito")                 == 0) p->atrito                 = valor;
    else if (strcmp(chave, "limite_rpm")             == 0) p->limite_rpm             = valor;
    else if (strcmp(chave, "limite_temperatura")     == 0) p->limite_temperatura     = valor;
    else if (strcmp(chave, "limite_corrente")        == 0) p->limite_corrente        = valor;
    else if (strcmp(chave, "limite_lambda")          == 0) p->limite_lambda          = valor;
    else if (strcmp(chave, "cut_in_ms")              == 0) p->cut_in_ms              = valor;
    else if (strcmp(chave, "velocidade_nominal_ms")  == 0) p->velocidade_nominal_ms  = valor;
    else if (strcmp(chave, "cut_out_ms")             == 0) p->cut_out_ms             = valor;
    else if (strcmp(chave, "potencia_nominal_w")     == 0) p->potencia_nominal_w     = valor;
    else if (strcmp(chave, "temperatura_ambiente")   == 0) p->temperatura_ambiente   = valor;
    else if (strcmp(chave, "altura_medicao_m")       == 0) p->altura_medicao_m       = valor;
    else if (strcmp(chave, "altura_rotor_m")         == 0) p->altura_rotor_m         = valor;
    else if (strcmp(chave, "rugosidade_n")           == 0) p->rugosidade_n           = valor;
    else if (strcmp(chave, "dt")                     == 0) p->dt                     = valor;
    else if (strcmp(chave, "modelo_cp")              == 0) p->modelo_cp              = valor;
    else if (strcmp(chave, "semente")                == 0) p->semente                = valor;
    else return 0;
    return 1;
}

/*
  carregar_parametros_arquivo()
  ─────────────────────────────────────────────────────────
  Le o arquivo de parametros fixos indicado por caminho_arquivo.
  Deve ser chamada UMA VEZ, no frame de inicializacao do VI,
  logo apos inicializar_planta() (ou sempre que o operador
  apertar um botao de "recarregar parametros").

  Retorno:
    0 = sucesso (arquivo lido, parametros aplicados)
    1 = arquivo nao encontrado / nao pode ser aberto
  Em qualquer um dos casos, use obter_status_parametros_arquivo()
  para ler uma mensagem detalhada (numero de parametros aplicados,
  ou motivo da falha).

  Se o arquivo nao for encontrado, a funcao NAO altera o
  comportamento da simulacao: simular_planta() continua usando
  os valores recebidos do LabVIEW normalmente, como se esta
  funcao nunca tivesse sido chamada.

  No LabVIEW:
    Return type : int32 (Numeric, Signed 32-bit Integer)
    Parametro 1 (caminho_arquivo):
      Type          : String
      String Format : C String Pointer
    Thread        : Run in UI thread
*/
DLL_EXPORT int carregar_parametros_arquivo(const char* caminho_arquivo) {
    FILE *f;
    char linha[256];
    char chave[128];
    char valor_txt[128];
    char *pos_igual;
    double valor;
    int linhas_aplicadas = 0;
    int linhas_ignoradas = 0;

    if (caminho_arquivo == NULL || caminho_arquivo[0] == '\0') {
        snprintf(ultimo_status_arquivo, sizeof(ultimo_status_arquivo),
                 "Erro: caminho de arquivo vazio.");
        return 1;
    }

    /* Comeca a partir dos valores padrao (funcao compartilhada com
       inicializar_planta) — qualquer chave ausente no arquivo mantem
       esse valor padrao. */
    aplicar_defaults(&param_arquivo);

    f = fopen(caminho_arquivo, "r");
    if (f == NULL) {
        snprintf(ultimo_status_arquivo, sizeof(ultimo_status_arquivo),
                 "Arquivo nao encontrado ou sem permissao: %s", caminho_arquivo);
        parametros_de_arquivo_carregados = 0;
        return 1;
    }

    while (fgets(linha, (int)sizeof(linha), f) != NULL) {
        aparar_espacos(linha);

        if (linha[0] == '\0' || linha[0] == '#') continue;

        pos_igual = strchr(linha, '=');
        if (pos_igual == NULL) { linhas_ignoradas++; continue; }

        *pos_igual = '\0';
        strncpy(chave, linha, sizeof(chave) - 1);
        chave[sizeof(chave) - 1] = '\0';
        strncpy(valor_txt, pos_igual + 1, sizeof(valor_txt) - 1);
        valor_txt[sizeof(valor_txt) - 1] = '\0';

        aparar_espacos(chave);
        aparar_espacos(valor_txt);

        if (chave[0] == '\0' || valor_txt[0] == '\0') { linhas_ignoradas++; continue; }

        valor = atof(valor_txt);
        if (aplicar_chave(&param_arquivo, chave, valor)) {
            linhas_aplicadas++;
        } else {
            linhas_ignoradas++;
        }
    }

    fclose(f);
    parametros_de_arquivo_carregados = 1;
    ruido_semeado = 0;   /* aplica a semente lida (se houver) no proximo ciclo */
    snprintf(ultimo_status_arquivo, sizeof(ultimo_status_arquivo),
             "OK: %d parametro(s) aplicados, %d linha(s) ignorada(s). Arquivo: %s",
             linhas_aplicadas, linhas_ignoradas, caminho_arquivo);
    return 0;
}

/*
  obter_status_parametros_arquivo()
  ─────────────────────────────────────────────────────────
  Consulta se o arquivo de parametros foi carregado com
  sucesso, e uma mensagem descrevendo o resultado da ultima
  chamada a carregar_parametros_arquivo(). Util para exibir
  no painel do LabVIEW se a leitura funcionou ou nao.

  No LabVIEW:
    Return type : void
    Parametro 1 (carregado):
      Type : Numeric, Signed 32-bit Integer, Pass: Pointer to Value
      (1 = arquivo carregado e em uso, 0 = usando valores do LabVIEW)
    Parametro 2 (mensagem):
      Type          : String, C String Pointer, Pass: Pointer to Value
      Minimum size  : 160
    Parametro 3 (tamanho_mensagem): Numeric, Signed 32-bit Integer, Pass: Value
      (normalmente 160, batendo com o Minimum size acima)
*/
DLL_EXPORT void obter_status_parametros_arquivo(int* carregado,
                                                  char* mensagem,
                                                  int tamanho_mensagem) {
    if (carregado) *carregado = parametros_de_arquivo_carregados;
    if (mensagem && tamanho_mensagem > 0) {
        snprintf(mensagem, (size_t)tamanho_mensagem, "%s", ultimo_status_arquivo);
    }
}

/*
  obter_parametros_ativos()
  ─────────────────────────────────────────────────────────
  Devolve os 19 parametros fixos ATUALMENTE EM USO pela
  simulacao — os valores lidos do arquivo (se
  carregar_parametros_arquivo() teve sucesso) ou os valores
  padrao (caso contrario). Nao precisa ser chamada a cada
  ciclo do loop principal — uma vez apos a inicializacao (ou
  apos recarregar o arquivo) e suficiente, ja que estes
  parametros nao mudam sozinhos durante a operacao.

  Use esta funcao para popular indicadores SOMENTE LEITURA no
  painel do LabVIEW (ex: um cluster ou um conjunto de Numeric
  Indicators), permitindo ao operador CONFERIR quais parametros
  fixos estao em vigor sem poder altera-los por ali — a unica
  forma de mudar esses valores continua sendo editar o arquivo
  de texto e chamar carregar_parametros_arquivo() novamente.

  No LabVIEW:
    Return type : void
    Todos os 19 parametros:
      Type : Numeric, 8-byte Double, Pass: Pointer to Value
    Thread : Run in UI thread
    Ordem idem a listada abaixo — igual a ordem dos parametros
    correspondentes em simular_planta().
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
) {
    if (diametro_rotor_m)      *diametro_rotor_m      = param_arquivo.diametro_rotor_m;
    if (densidade_ar)          *densidade_ar          = param_arquivo.densidade_ar;
    if (cp)                    *cp                    = param_arquivo.cp;
    if (eficiencia_gerador)    *eficiencia_gerador    = param_arquivo.eficiencia_gerador;
    if (inercia)               *inercia               = param_arquivo.inercia;
    if (atrito)                *atrito                = param_arquivo.atrito;
    if (limite_rpm)            *limite_rpm            = param_arquivo.limite_rpm;
    if (limite_temperatura)    *limite_temperatura    = param_arquivo.limite_temperatura;
    if (limite_corrente)       *limite_corrente       = param_arquivo.limite_corrente;
    if (limite_lambda)         *limite_lambda         = param_arquivo.limite_lambda;
    if (cut_in_ms)             *cut_in_ms             = param_arquivo.cut_in_ms;
    if (velocidade_nominal_ms) *velocidade_nominal_ms = param_arquivo.velocidade_nominal_ms;
    if (cut_out_ms)            *cut_out_ms            = param_arquivo.cut_out_ms;
    if (potencia_nominal_w)    *potencia_nominal_w    = param_arquivo.potencia_nominal_w;
    if (temperatura_ambiente)  *temperatura_ambiente  = param_arquivo.temperatura_ambiente;
    if (altura_medicao_m)      *altura_medicao_m      = param_arquivo.altura_medicao_m;
    if (altura_rotor_m)        *altura_rotor_m        = param_arquivo.altura_rotor_m;
    if (rugosidade_n)          *rugosidade_n          = param_arquivo.rugosidade_n;
    if (dt)                    *dt                    = param_arquivo.dt;
}

/* ===========================================================
   RUIDO DE VENTO (TURBULENCIA)
   ─────────────────────────────────────────────────────────
   Vento real nunca e perfeitamente constante — mesmo em
   condicoes "estaveis", existe turbulencia natural (pequenas
   rajadas). Sem isso, o vento de cada cenario fica um degrau
   artificial e perfeitamente plano, o que nao acontece na
   pratica.

   Este modelo usa um processo de Ornstein-Uhlenbeck discretizado
   (um "random walk" que tende a voltar pra media, suavizado no
   tempo) em vez de ruido branco puro. Ruido branco (um numero
   aleatorio novo, independente, a cada ciclo de 50ms) pareceria
   um "tremor" irreal, trocando de valor bruscamente 20x por
   segundo. O Ornstein-Uhlenbeck, em vez disso, produz flutuacoes
   suaves e correlacionadas no tempo — parecidas com rajadas reais,
   que duram alguns segundos, nao alguns milissegundos.
   =========================================================== */

/* Aplica turbulencia sobre o vento base do cenario/operador.
   intensidade = fracao do vento medio usada como amplitude do
   ruido (ex: 0.10 = rajadas de ate ~10% do vento medio).
   tau = "constante de tempo" da rajada em segundos — controla
   quao rapido o ruido muda; valores maiores (3-5s) dao rajadas
   mais lentas e suaves, valores menores (0.5-1s) dao rajadas
   mais curtas e nervosas. */
/* Semeia o gerador aleatorio uma vez. Com "semente" > 0 no arquivo de
   parametros a sequencia de ruido e sempre a mesma (ensaios repetiveis,
   comparacao justa entre controladores); com 0 usa o relogio. */
static void semear_ruido(void) {
    if (ruido_semeado) return;
    if (param_arquivo.semente > 0.0) srand((unsigned int)param_arquivo.semente);
    else                             srand((unsigned int)time(NULL));
    ruido_semeado = 1;
}

static double aplicar_ruido_vento(double vento_base, double dt,
                                    double intensidade, double tau) {
    double amplitude, incremento_aleatorio;

    if (vento_base <= 0.0 || dt <= 0.0) return vento_base;

    semear_ruido();

    if (tau <= 0.0) tau = 3.0;
    amplitude = vento_base * intensidade;

    /* numero aleatorio uniforme em [-1, 1] */
    incremento_aleatorio = ((double)rand() / (double)RAND_MAX) * 2.0 - 1.0;

    /* Ornstein-Uhlenbeck discretizado:
       ruido_novo = ruido_atual - (ruido_atual/tau)*dt + choque_aleatorio
       O primeiro termo puxa o ruido de volta a zero (media) aos
       poucos; o segundo termo injeta a variacao aleatoria a cada
       ciclo, escalada por sqrt(dt) (convencao padrao para processos
       estocasticos, mantendo a variancia correta independente do
       tamanho do passo de tempo). */
    ruido_vento += (-ruido_vento / tau) * dt
                 + amplitude * incremento_aleatorio * sqrt(dt);

    /* Limita a flutuacao a +-30% do vento base — evita vento
       negativo e picos absurdos mesmo com varios ciclos de sorte
       na mesma direcao. */
    ruido_vento = clamp(ruido_vento, -vento_base * 0.30, vento_base * 0.30);

    return vento_base + ruido_vento;
}

/* ===========================================================
   RUIDO DE SENSOR (PICOS ESPURIOS)
   ─────────────────────────────────────────────────────────
   Diferente da turbulencia (aplicar_ruido_vento, acima), que
   representa uma variacao FISICA real do vento, isso aqui
   representa RUIDO DE INSTRUMENTACAO — interferencia eletrica,
   glitch de conversor A/D, mau contato, etc. Sao picos raros,
   de 1 ciclo so (alguns milissegundos), que NAO tem significado
   fisico: e "sujeira" na medicao que um sistema de controle bem
   projetado deveria filtrar (ex: media movel, filtro passa-baixa)
   antes de usar o sinal para qualquer decisao de controle.

   Se o operador/desenvolvedor do painel LabVIEW nao implementar
   nenhum filtro no sinal de vento antes de exibi-lo ou usa-lo,
   esses picos aparecem crus na interface — esse e o comportamento
   intencional, para fins didaticos (ensinar a necessidade de
   filtragem de sinal). =========================================================== */

/* Aplica um ruido impulsivo raro sobre o vento.
   probabilidade = chance de ocorrer um pico neste ciclo (0.0 a 1.0)
   amplitude_max = pico maximo, como fracao do vento base (ex: 0.5 = ate 50%) */
static double aplicar_ruido_sensor(double vento_base, double probabilidade,
                                     double amplitude_max) {
    double sorteio, direcao, magnitude, resultado;

    if (vento_base <= 0.0) return vento_base;
    semear_ruido();

    sorteio = (double)rand() / (double)RAND_MAX;
    if (sorteio >= probabilidade) return vento_base;  /* sem pico neste ciclo */

    direcao   = (rand() % 2 == 0) ? 1.0 : -1.0;
    magnitude = (double)rand() / (double)RAND_MAX;      /* 0 a 1, intensidade do pico */
    resultado = vento_base + direcao * amplitude_max * magnitude * vento_base;

    /* mesmo um glitch de sensor nao deveria dar vento negativo —
       trava em 0 como piso de seguranca */
    return dmax(resultado, 0.0);
}

/* ===========================================================
   TURBULENCIA DE DIRECAO DO VENTO
   ─────────────────────────────────────────────────────────
   Mesmo principio da turbulencia de velocidade (Ornstein-
   Uhlenbeck), mas aplicado ao angulo de direcao do vento, em
   graus. O vento nao sopra numa direcao perfeitamente fixa —
   oscila alguns graus para os lados ao longo do tempo, mesmo
   dentro do mesmo cenario/condicao geral.
   =========================================================== */
static double aplicar_ruido_direcao(double direcao_base, double dt,
                                      double amplitude_graus, double tau) {
    double incremento_aleatorio;

    if (dt <= 0.0) return direcao_base;
    semear_ruido();
    if (tau <= 0.0) tau = 4.0;

    incremento_aleatorio = ((double)rand() / (double)RAND_MAX) * 2.0 - 1.0;
    ruido_direcao_vento += (-ruido_direcao_vento / tau) * dt
                         + amplitude_graus * incremento_aleatorio * sqrt(dt);
    /* limite de seguranca -- evita que o ruido acumule indefinidamente
       em alguma direcao por uma sequencia improvavel de sorteios */
    ruido_direcao_vento = clamp(ruido_direcao_vento,
                                 -amplitude_graus * 2.5, amplitude_graus * 2.5);

    return direcao_base + ruido_direcao_vento;
}

/* Normaliza um angulo em graus para o intervalo [0, 360) */
static double normalizar_angulo(double a) {
    double r = fmod(a, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

/* Calcula a menor diferenca angular entre dois angulos (em graus),
   respeitando a natureza circular de uma direcao (ex: 350 graus e
   10 graus estao a apenas 20 graus de distancia, nao 340).
   Resultado no intervalo [-180, +180]. Positivo = "a" esta no
   sentido horario de "b". */
static double erro_angular(double a, double b) {
    double diff = fmod(a - b + 180.0, 360.0);
    if (diff < 0.0) diff += 360.0;
    return diff - 180.0;
}

/* Move "atual" em direcao a "alvo" no maximo "passo" (sem pular). */
static double mover_para(double atual, double alvo, double passo) {
    if (alvo > atual + passo) return atual + passo;
    if (alvo < atual - passo) return atual - passo;
    return alvo;
}

/* Igual, para angulos 0-360: anda pelo caminho mais curto. */
static double mover_angulo(double atual, double alvo, double passo) {
    double e = erro_angular(alvo, atual);   /* -180..+180 */
    double r;
    if (e >  passo) e =  passo;
    if (e < -passo) e = -passo;
    r = fmod(atual + e, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

DLL_EXPORT void simular_planta(
    /* ── ENTRADAS DINAMICAS (mudam a cada ciclo de operacao) ──────────
       Os parametros "fixos" de projeto da turbina (diametro,
       densidade do ar, limites de protecao, curva de potencia,
       altura, rugosidade, etc.) NAO fazem mais parte desta lista —
       eles vem do arquivo carregado por carregar_parametros_arquivo()
       (ou dos valores padrao, se nenhum arquivo foi carregado). Veja
       obter_parametros_ativos() para consulta-los somente leitura.
    ──────────────────────────────────────────────────────────────── */
    int    cenario,
    int    iniciar_sequencia,
    int    comando_reset,
    double vento_medido_ms,
    double direcao_vento_graus,     /* direcao "verdadeira" do vento (0-360, 0=Norte).
                                        Recebe ruido de turbulencia internamente, assim
                                        como a velocidade do vento. */
    double posicao_nacele_graus,    /* posicao ATUAL da nacele (0-360), comandada por
                                        um controlador EXTERNO (CLP) com base na leitura
                                        de out_direcao_vento_graus -- este modulo NAO
                                        decide para onde girar, apenas aplica o efeito
                                        fisico do (des)alinhamento na potencia capturada */
    double angulo_pa_graus,
    double carga_pu,
    double freio_pu,
    int    falha_sensor_vento,
    int    falha_sensor_rpm,
    int    falha_freio,
    int    falha_gerador,
    double dt,
    /* SAIDAS 0-30 (numeracao mantida como comentario historico) */
    int*    out_estado_atual,
    double* out_tempo_no_estado_s,
    double* out_tempo_restante_s,
    double* out_vento_rotor_ms,
    double* out_direcao_vento_graus,  /* direcao do vento MEDIDA (com ruido) —
                                          e o que um controlador externo (CLP) deve ler
                                          para decidir o comando de yaw */
    double* out_erro_yaw_graus,       /* diferenca angular entre o vento e a nacele,
                                          de -180 a +180 -- 0 = perfeitamente alinhado */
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
    double* out_freio_real_pu)
{
    /* Variaveis locais — declaradas no inicio (padrao C99) */
    int    idx;
    double vento, vento_sensor, vr, vr_medido, ar, pv, fp, pm;
    double pa_cmd, passo_pa, tmax, kcar;
    double direcao_medida, erro_yaw, fp_yaw;
    double omega, oref, ta, tc, tf, tat, on;
    double omega_rotor, raio, vp, lam, pel, ten, cor;
    double aq, re;
    double raio_r, lam_c, cp_atual, cq;
    int    usar_heier, no_teto = 0;
    double rho, cp_, ef, car, fre, atr, in_;
    double tamb, lrpm, ltmp, lcor, llam, ci, nom, co, pn;

    /* ── PASSO 0: Os parametros "fixos" de projeto da turbina nao sao
       mais recebidos como argumentos desta funcao — vem diretamente
       da struct param_arquivo (preenchida por carregar_parametros_arquivo,
       ou com os valores padrao se nenhum arquivo foi carregado ainda).
       Isso mantem o restante do codigo abaixo identico, ja que essas
       variaveis locais tem os mesmos nomes que os antigos parametros. */
    double diametro_rotor_m      = param_arquivo.diametro_rotor_m;
    double densidade_ar          = param_arquivo.densidade_ar;
    double cp                    = param_arquivo.cp;
    double eficiencia_gerador    = param_arquivo.eficiencia_gerador;
    double inercia               = param_arquivo.inercia;
    double atrito                = param_arquivo.atrito;
    double limite_rpm            = param_arquivo.limite_rpm;
    double limite_temperatura    = param_arquivo.limite_temperatura;
    double limite_corrente       = param_arquivo.limite_corrente;
    double limite_lambda         = param_arquivo.limite_lambda;
    double cut_in_ms             = param_arquivo.cut_in_ms;
    double velocidade_nominal_ms = param_arquivo.velocidade_nominal_ms;
    double cut_out_ms            = param_arquivo.cut_out_ms;
    double potencia_nominal_w    = param_arquivo.potencia_nominal_w;
    double temperatura_ambiente  = param_arquivo.temperatura_ambiente;
    double altura_medicao_m      = param_arquivo.altura_medicao_m;
    double altura_rotor_m        = param_arquivo.altura_rotor_m;
    double rugosidade_n          = param_arquivo.rugosidade_n;

    /* ── PASSO 1: Zera todas as saidas ─────────────────────────────────
       Verifica ponteiro antes de escrever (protecao contra NULL).
       Terminal nao conectado no LabVIEW = ponteiro NULL.
       Sem esta verificacao a DLL crasha ao tentar escrever em NULL.
    ─────────────────────────────────────────────────────────────────── */
    if(out_estado_atual)              *out_estado_atual             = 0;
    if(out_tempo_no_estado_s)         *out_tempo_no_estado_s        = 0.0;
    if(out_tempo_restante_s)          *out_tempo_restante_s         = -1.0;
    if(out_vento_rotor_ms)            *out_vento_rotor_ms           = 0.0;
    if(out_area_rotor_m2)             *out_area_rotor_m2            = 0.0;
    if(out_potencia_vento_w)          *out_potencia_vento_w         = 0.0;
    if(out_potencia_mecanica_w)       *out_potencia_mecanica_w      = 0.0;
    if(out_potencia_eletrica_w)       *out_potencia_eletrica_w      = 0.0;
    if(out_rpm)                       *out_rpm                      = 0.0;
    if(out_omega_rad_s)               *out_omega_rad_s              = 0.0;
    if(out_torque_aerodinamico_nm)    *out_torque_aerodinamico_nm   = 0.0;
    if(out_torque_carga_nm)           *out_torque_carga_nm          = 0.0;
    if(out_torque_freio_nm)           *out_torque_freio_nm          = 0.0;
    if(out_velocidade_ponta_pa_ms)    *out_velocidade_ponta_pa_ms   = 0.0;
    if(out_lambda)                    *out_lambda                   = 0.0;
    if(out_tensao_v)                  *out_tensao_v                 = 0.0;
    if(out_corrente_a)                *out_corrente_a               = 0.0;
    if(out_temperatura_c)             *out_temperatura_c            = temperatura_atual;
    if(out_vento_rampa_interno_ms)    *out_vento_rampa_interno_ms   = 0.0;
    if(out_dt_ultimo_s)               *out_dt_ultimo_s              = dt;
    if(out_alarme_vento_baixo)        *out_alarme_vento_baixo       = 0;
    if(out_alarme_cut_out)            *out_alarme_cut_out           = 0;
    if(out_alarme_sobrevelocidade)    *out_alarme_sobrevelocidade   = 0;
    if(out_alarme_ponta_pa_alta)      *out_alarme_ponta_pa_alta     = 0;
    if(out_alarme_sobrecarga)         *out_alarme_sobrecarga        = 0;
    if(out_alarme_temperatura)        *out_alarme_temperatura       = 0;
    if(out_alarme_freio_falhou)       *out_alarme_freio_falhou      = 0;
    if(out_alarme_sensor)             *out_alarme_sensor            = 0;
    if(out_alarme_gerador)            *out_alarme_gerador           = 0;
    if(out_alarme_operacao_insegura)  *out_alarme_operacao_insegura = 0;
    if(out_alarme_parametro_invalido) *out_alarme_parametro_invalido= 0;
    if(out_angulo_pa_real_graus)      *out_angulo_pa_real_graus     = pa_atual;
    if(out_posicao_nacele_real_graus) *out_posicao_nacele_real_graus = nac_atual;
    if(out_carga_real_pu)             *out_carga_real_pu            = carga_atual;
    if(out_freio_real_pu)             *out_freio_real_pu            = freio_atual;

    /* ── PASSO 2: Valida dt ─────────────────────────────────────────────
       dt invalido = retorna sem calcular nada.
       dt muito grande = usa 0.1s para evitar instabilidade numerica.
    ─────────────────────────────────────────────────────────────────── */
    if(dt <= 0.0) return;
    if(dt > 0.5) {
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
        dt = 0.1;
    }
    if(out_dt_ultimo_s) *out_dt_ultimo_s = dt;

    /* ── PASSO 3: Comando de reset ──────────────────────────────────────
       Se operador pulsou RESET, zera tudo imediatamente.
    ─────────────────────────────────────────────────────────────────── */
    if(comando_reset) resetar_planta();

    /* ── PASSO 4: Selecao de cenario ────────────────────────────────────
       Tres modos:
       a) PARADA: cenario = 0 e iniciar_sequencia = 0. Nenhum cenario
          ativo: vento zero (turbina desacelera ate parar). NAO existe
          modo manual de vento: o vento vem sempre do cenario.
       b) FIXO: cenario = 1..12 e iniciar_sequencia = 0. O cenario
          escolhido fica ativo por tempo INDETERMINADO.
       c) SEQUENCIA: iniciar_sequencia = 1 (nivel, mantido em 1). Passa
          por S1..S12 e volta a S1, DURACAO_CENARIO_S (20 s) em cada um.
          Ao soltar iniciar_sequencia, volta ao modo FIXO (ou PARADA se cenario = 0).
    ─────────────────────────────────────────────────────────────────── */
    if(cenario < 0 || cenario > N_CENARIOS) cenario = 0;
    if(iniciar_sequencia) {
        if(!seq_ativa) {
            seq_ativa       = 1;
            estado_atual    = 1;
            tempo_no_estado = 0.0;
            vento_rampa     = 0.0;
        }
    } else {
        if(seq_ativa) {
            seq_ativa        = 0;
            estado_atual     = cenario;
            tempo_no_estado  = 0.0;
            vento_rampa      = 0.0;
            cenario_anterior = cenario;
        } else if(cenario != cenario_anterior) {
            estado_atual    = cenario;
            tempo_no_estado = 0.0;
            vento_rampa     = 0.0;
        }
    }
    cenario_anterior = cenario;

    /* Comando de pa do Controlador (guardado ANTES do cenario, pois o
       cenario S11 sobrescreve angulo_pa_graus com 0). */
    pa_cmd = clamp(angulo_pa_graus, 0.0, 90.0);

    if(estado_atual == 0) {
        vento_medido_ms     = 0.0;
        direcao_vento_graus = 180.0;
    }
    if(estado_atual > 0) {
        double tamb_c = (temperatura_ambiente > 0.0) ? temperatura_ambiente : 25.0;
        aplicar_cenario(estado_atual, dt,
            &vento_medido_ms, &direcao_vento_graus,
            &carga_pu, &freio_pu, &angulo_pa_graus,
            &tamb_c, &falha_sensor_vento, &falha_freio, &falha_gerador);
        temperatura_ambiente = tamb_c;

        tempo_no_estado += dt;
        if(seq_ativa) {
            if(out_tempo_restante_s)
                *out_tempo_restante_s = dmax(0.0, DURACAO_CENARIO_S - tempo_no_estado);
            if(tempo_no_estado >= DURACAO_CENARIO_S) {
                estado_atual    = (estado_atual % N_CENARIOS) + 1;
                tempo_no_estado = 0.0;
                vento_rampa     = 0.0;
            }
        }
    }

    /* Atualiza saidas de estado */
    idx = (estado_atual >= 0 && estado_atual < N_EST) ? estado_atual : 0;
    if(out_estado_atual)      *out_estado_atual      = estado_atual;
    if(out_tempo_no_estado_s) *out_tempo_no_estado_s = tempo_no_estado;
    snprintf(g_nome, 64, "%s", EST[idx]);

    /* ── PASSO 5: Valida parametro obrigatorio ───────────────────────────
       diametro_rotor_m e usado em divisao — nao pode ser zero.
       Retorna com alarme se nao foi configurado.
    ─────────────────────────────────────────────────────────────────── */
    if(diametro_rotor_m <= 0.0) {
        if(out_alarme_parametro_invalido) *out_alarme_parametro_invalido = 1;
        snprintf(g_msg, 256, "ERRO: diametro_rotor_m nao configurado. Use 77.0");
        return;
    }

    /* ── PASSO 6: Valores padrao para parametros nao configurados ────────
       Se o usuario deixou um campo em 0, usa valor padrao fisicamente correto.
    ─────────────────────────────────────────────────────────────────── */
    rho  = (densidade_ar         > 0.0) ? densidade_ar         : 1.2256;
    cp_  = clamp((cp             > 0.0) ? cp             : 0.40,  0.0, 0.593);
    ef   = clamp((eficiencia_gerador>0.0)? eficiencia_gerador : 0.92,  0.0, 1.0);
    /* Atuadores: carga e freio andam ate o comando na taxa maxima */
    carga_atual = mover_para(carga_atual, clamp(carga_pu, 0.0, 1.5), TAXA_CARGA_PU_S * dt);
    freio_atual = mover_para(freio_atual, clamp(freio_pu, 0.0, 1.0), TAXA_FREIO_PU_S * dt);
    car  = carga_atual;
    fre  = freio_atual;
    atr  = clamp((atrito         > 0.0) ? atrito         : 2.0,   0.0, 50.0);
    in_  = (inercia              > 0.1) ? inercia         : 500.0;
    tamb = (temperatura_ambiente > 0.0) ? temperatura_ambiente : 25.0;
    lrpm = (limite_rpm           > 0.0) ? limite_rpm      : 1800.0;
    ltmp = (limite_temperatura   > 0.0) ? limite_temperatura : 80.0;
    lcor = (limite_corrente      > 0.0) ? limite_corrente  : 3000.0;
    llam = (limite_lambda        > 0.0) ? limite_lambda    : 10.0;
    ci   = (cut_in_ms            > 0.0) ? cut_in_ms        : 3.0;
    nom  = (velocidade_nominal_ms> 0.0) ? velocidade_nominal_ms : 12.0;
    co   = (cut_out_ms           > 0.0) ? cut_out_ms       : 25.0;
    pn   = (potencia_nominal_w   > 0.0) ? potencia_nominal_w : 1500000.0;
    (void)nom;

    /* ── PASSO 7: Processamento do vento ─────────────────────────────────
       Dois sinais distintos:
         vento REAL   = vento do cenario + turbulencia (fisica). E o que
                        empurra o rotor: potencia, torque, lambda e os
                        alarmes da planta usam este.
         vento MEDIDO = vento real + picos de sensor, ou zero se o sensor
                        falhou. E so o que o controlador LE (saida
                        out_vento_rotor_ms); nao entra na fisica.
       Assim, na falha do sensor (S7) a turbina continua recebendo vento
       e o controlador e que fica "cego"; e os picos de sensor sujam a
       leitura sem gerar potencia espuria.
       Os dois sao corrigidos para a altura do rotor (lei de potencia).
    ─────────────────────────────────────────────────────────────────── */
    vento = aplicar_ruido_vento(vento_medido_ms, dt, 0.10, 3.0);  /* turbulencia fisica: rajadas suaves de ~3s */
    vento_sensor = aplicar_ruido_sensor(vento, 0.02, 0.5);        /* ruido de sensor: picos raros (~2%/ciclo), ate 50% */
    if(falha_sensor_vento) {
        vento_sensor = 0.0;
        if(out_alarme_sensor) *out_alarme_sensor = 1;
    }
    vr = clamp(vento_altura(vento, altura_medicao_m, altura_rotor_m, rugosidade_n),
               0.0, 60.0);
    vr_medido = clamp(vento_altura(vento_sensor, altura_medicao_m, altura_rotor_m, rugosidade_n),
                      0.0, 60.0);
    if(out_vento_rampa_interno_ms) *out_vento_rampa_interno_ms = vento_rampa;

    /* ── PASSO 7b: Processamento da direcao do vento e erro de yaw ────────
       A direcao "verdadeira" do vento recebe turbulencia (oscila alguns
       graus ao longo do tempo, igual a velocidade). O resultado e
       normalizado para 0-360 e exposto em out_direcao_vento_graus —
       esse e o sinal que um controlador EXTERNO (CLP) deve ler para
       decidir o comando de yaw. Este modulo apenas recebe de volta a
       posicao ATUAL da nacele (posicao_nacele_graus, vinda de fora) e
       calcula o quanto isso desalinha a captura de potencia.
    ─────────────────────────────────────────────────────────────────── */
    direcao_medida = aplicar_ruido_direcao(direcao_vento_graus, dt, 15.0, 4.0);
    direcao_medida = normalizar_angulo(direcao_medida);
    if(out_direcao_vento_graus) *out_direcao_vento_graus = direcao_medida;

    /* Atuador de yaw: a nacele gira ate a posicao comandada a no maximo
       TAXA_NACELE_GRAUS_S graus/s, pelo caminho mais curto. Na primeira
       chamada (ou apos reset) ela assume a posicao comandada. */
    if(!nac_inicializada) {
        nac_atual = normalizar_angulo(posicao_nacele_graus);
        nac_inicializada = 1;
    } else {
        nac_atual = mover_angulo(nac_atual, normalizar_angulo(posicao_nacele_graus),
                                 TAXA_NACELE_GRAUS_S * dt);
    }
    if(out_posicao_nacele_real_graus) *out_posicao_nacele_real_graus = nac_atual;
    erro_yaw = erro_angular(direcao_medida, nac_atual);
    if(out_erro_yaw_graus) *out_erro_yaw_graus = erro_yaw;

    /* Fator de perda por desalinhamento: cos^2(erro), formula padrao da
       industria para relacionar erro de yaw com perda de captura de
       potencia. O erro e limitado a +-90 graus antes do cosseno --
       acima disso a formula deixa de ter sentido fisico (o rotor
       estaria de lado ou de costas para o vento), e o modelo trata
       como perda total (fp_yaw = 0), nao uma "recuperacao" espuria. */
    fp_yaw = cos(clamp(fabs(erro_yaw), 0.0, 90.0) * M_PI / 180.0);
    fp_yaw = fp_yaw * fp_yaw;

    /* ── PASSO 8: Calculo de potencia ────────────────────────────────────
       P_vento    = 0.5 * rho * A * v^3
       fator_yaw  = cos^2(erro) — reduz captura quando desalinhado do vento
       Dois modelos de Cp (chave modelo_cp do arquivo):
         0 (TCC):  P_mec = P_vento * cp * cos(pa) * fyaw    (Cp constante)
         1 (Heier): P_mec = P_vento * Cp(lambda, pa) * fyaw
       No modelo 1 a potencia cai sozinha quando o rotor dispara (lambda
       alto) ou quando o vento sobe com a rotacao fixa (lambda baixo), e
       o efeito da pa vem de dentro da curva -- nao ha cos(pa).
    ─────────────────────────────────────────────────────────────────── */
    ar = calc_area(diametro_rotor_m);
    pv = calc_p_vento(rho, ar, vr);
    /* Atuador de pitch: a pa vai ate o angulo comandado a no maximo
       TAXA_PA_GRAUS_S graus/s. Em S11 ela esta travada: fica parada no angulo real
       em que estava e ignora qualquer comando. */
    if(estado_atual == 11) {
        /* travada: pa_atual nao muda */
    } else {
        passo_pa = TAXA_PA_GRAUS_S * dt;
        pa_atual = mover_para(pa_atual, pa_cmd, passo_pa);
    }
    if(out_angulo_pa_real_graus) *out_angulo_pa_real_graus = pa_atual;
    if(out_carga_real_pu)        *out_carga_real_pu        = carga_atual;
    if(out_freio_real_pu)        *out_freio_real_pu        = freio_atual;
    usar_heier = (param_arquivo.modelo_cp >= 0.5);
    raio_r     = diametro_rotor_m / 2.0;
    if(usar_heier) {
        /* lambda ATUAL, com a rotacao do inicio do passo e o vento REAL */
        lam_c = (vr > 0.1)
              ? (rpm_atual * 2.0 * M_PI / 60.0 / RELACAO_TRANSMISSAO) * raio_r / vr
              : 0.0;
        if(lam_c < LAMBDA_MIN) lam_c = LAMBDA_MIN;
        cp_atual = cp_heier(lam_c, pa_atual) * (cp_ / CP_MAX_HEIER);
        fp = 1.0;                      /* pa ja esta dentro de Cp(lambda, beta) */
    } else {
        lam_c    = LAMBDA_MIN;         /* nao usado no modelo 0 */
        cp_atual = cp_;
        fp = clamp(cos(pa_atual * M_PI / 180.0), 0.0, 1.0);
    }
    pm = pv * cp_atual * fp * fp_yaw;  /* sem curva de potencia: quem limita e o controlador (pitch/carga/freio) */

    /* ── PASSO 9: Dinamica do rotor ──────────────────────────────────────
       Equacao de Newton rotacional:
         alfa = (T_aero - T_carga - T_freio - T_atrito) / Inercia
         omega_novo = omega_atual + alfa * dt
    ─────────────────────────────────────────────────────────────────── */
    omega = rpm_atual * 2.0 * M_PI / 60.0;
    oref  = dmax(omega, 1.0);  /* evita divisao por zero */

    if(usar_heier) {
        /* Modelo 1: torque pelo coeficiente de torque Cq = Cp/lambda,
           que nao diverge com o rotor parado (T = P/omega divergiria).
             T_rotor = 0,5*rho*A*R*v^2*Cq    (refletido no gerador: /75)
           Com o rotor parado e a pa em 0 grau, Cq ~ 0,007: o torque de
           partida fica perto do nominal do gerador, como numa turbina
           real (que parte devagar), e nao 20x acima. */
        cq = cp_atual / lam_c;
        if(cq > CQ_MAX) cq = CQ_MAX;
        ta = 0.5 * rho * ar * raio_r * vr * vr * cq * fp_yaw / RELACAO_TRANSMISSAO;
    } else {
        ta  = pm / oref;           /* torque aerodinamico: T = P/omega */
        /* Limite de torque na partida (ver CQ_MAX): vale no eixo do gerador */
        tmax = 0.5 * rho * ar * raio_r * vr * vr * CQ_MAX
               * fp * fp_yaw / RELACAO_TRANSMISSAO;
        if(ta > tmax) ta = tmax;
    }
    /* Torque da carga eletrica: carga 1,0 pu a 1500 rpm absorve a
       potencia nominal (pn) no eixo do gerador. */
    kcar = pn / ((RPM_NOM_GER * 2.0 * M_PI / 60.0) * RPM_NOM_GER);
    tc  = car * kcar * rpm_atual;
    /* Freio mecanico dimensionado em 2x o torque nominal do gerador
       (pn / omega_nominal = ~19 kNm para 1,5 MW a 1500 rpm). */
    tf  = fre * 2.0 * kcar * RPM_NOM_GER;
    tat = atr * omega;            /* torque de atrito viscoso (Nm por rad/s) */

    /* Falha no freio: responde apenas 15% do comando */
    if(falha_freio) {
        tf *= 0.15;
        if(out_alarme_freio_falhou)      *out_alarme_freio_falhou      = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }

    /* Integracao de Euler: omega_novo = omega + (somaT/I)*dt */
    on = omega + ((ta - tc - tf - tat) / in_) * dt;
    if(on < 0.0) on = 0.0;
    rpm_atual = on * 60.0 / (2.0 * M_PI);

    /* Limite fisico de seguranca numerica: acima de 3x o limite de rpm a
       turbina estaria destruida; o valor e so um teto para a simulacao
       nao divergir. O alarme de sobrevelocidade dispara muito antes. */
    if(rpm_atual >= 3.0 * lrpm) {
        rpm_atual = 3.0 * lrpm;
        no_teto = 1;               /* avisado na mensagem de status (PASSO 14) */
    }

    /* Sem cut-out automatico: o vento acima de cut_out_ms apenas ACENDE
       o alarme (informativo). Quem tira a turbina de operacao
       (pa em bandeira, freio) e o controlador. */
    if(vr >= co && out_alarme_cut_out) *out_alarme_cut_out = 1;
    omega = rpm_atual * 2.0 * M_PI / 60.0;

    /* Velocidade da ponta da pa e lambda (tip speed ratio) —
       calculados a partir da velocidade angular do ROTOR (lado lento
       da caixa de engrenagens), obtida dividindo omega do gerador
       pela relacao de transmissao 75:1. Sem essa correcao, o RPM do
       gerador (ate ~1800) e usado direto com o raio do rotor inteiro,
       gerando velocidades de ponta de pa fisicamente impossiveis
       (milhares de m/s) e, por consequencia, lambda e corrente
       incoerentes, o que provoca aquecimento irreal no modelo termico. */
    raio        = diametro_rotor_m / 2.0;
    omega_rotor = omega / RELACAO_TRANSMISSAO;
    vp          = omega_rotor * raio;
    lam         = (vr > 0.1) ? vp / vr : 0.0;

    /* ── PASSO 10: Calculo eletrico ──────────────────────────────────────
       Modelo simplificado didatico:
         tensao proporcional ao RPM
         corrente = potencia / tensao
    ─────────────────────────────────────────────────────────────────── */
    /* Potencia eletrica = potencia que a carga retira do eixo x
       eficiencia do gerador (coerente com o torque de carga). Acima de
       1,0 pu e sobrecarga: pode passar da nominal ate 150%. */
    pel = clamp(ef * car * kcar * rpm_atual * omega, 0.0, 1.5 * pn);
    if(car > 1.0) {
        if(out_alarme_sobrecarga)        *out_alarme_sobrecarga        = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }
    if(falha_gerador) {
        pel *= 0.1;
        if(out_alarme_gerador)           *out_alarme_gerador           = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }
    ten = rpm_atual * K_TENSAO;
    cor = (ten > 1.0) ? pel / ten : 0.0;

    /* ── PASSO 11: Modelo termico ────────────────────────────────────────
       Aquecimento: efeito Joule (I^2*R) + carga mecanica
       Resfriamento: troca de calor com o ambiente
       dT/dt = aquecimento - resfriamento
    ─────────────────────────────────────────────────────────────────── */
    aq = cor * cor * K_AQUECIMENTO_JOULE + car * 0.4;
    re = (temperatura_atual - tamb) * 0.03;
    temperatura_atual += (aq - re) * dt;
    if(temperatura_atual < tamb) temperatura_atual = tamb;

    /* ── PASSO 12: Verifica alarmes ──────────────────────────────────────
       alarme_operacao_insegura = 1 se qualquer alarme critico ativo.
    ─────────────────────────────────────────────────────────────────── */
    if(vr < ci) {
        if(out_alarme_vento_baixo) *out_alarme_vento_baixo = 1;
    }
    if(rpm_atual > lrpm) {
        if(out_alarme_sobrevelocidade)   *out_alarme_sobrevelocidade   = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }
    if(lam > llam) {
        if(out_alarme_ponta_pa_alta)     *out_alarme_ponta_pa_alta     = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }
    if(cor > lcor) {
        if(out_alarme_sobrecarga)        *out_alarme_sobrecarga        = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }
    if(temperatura_atual > ltmp) {
        if(out_alarme_temperatura)       *out_alarme_temperatura       = 1;
        if(out_alarme_operacao_insegura) *out_alarme_operacao_insegura = 1;
    }

    /* ── PASSO 13: Preenche saidas numericas ─────────────────────────────
       Verifica ponteiro antes de escrever — protecao contra NULL.
       A maioria dos valores passa pelo filtro de exibicao (suavizar),
       que amacia a leitura no painel sem alterar a fisica interna.
       EXCECAO PROPOSITAL: out_vento_rotor_ms fica SEM filtro -- e o
       vento MEDIDO (leitura do sensor na altura do rotor), que deve
       mostrar a turbulencia e os picos de sensor crus, e zero na falha
       do sensor, para fins didaticos (ver TAU_DISPLAY, acima). out_area_rotor_m2
       tambem fica sem filtro por ser uma constante geometrica, nunca
       varia ciclo a ciclo.
    ─────────────────────────────────────────────────────────────────── */
    if(out_vento_rotor_ms)         *out_vento_rotor_ms         = vr_medido;   /* vento MEDIDO, SEM filtro (proposital) */
    if(out_area_rotor_m2)          *out_area_rotor_m2          = ar;   /* constante, sem filtro */
    if(out_potencia_vento_w)       *out_potencia_vento_w       = suavizar(&media_pvento, pv, dt);
    if(out_potencia_mecanica_w)    *out_potencia_mecanica_w    = suavizar(&media_pmec, pm, dt);
    if(out_potencia_eletrica_w)    *out_potencia_eletrica_w    = suavizar(&media_pele, pel, dt);
    if(out_rpm)                    *out_rpm = falha_sensor_rpm ? -1.0 : suavizar(&media_rpm_disp, rpm_atual, dt);
    if(out_omega_rad_s)            *out_omega_rad_s            = suavizar(&media_omega, omega, dt);
    if(out_torque_aerodinamico_nm) *out_torque_aerodinamico_nm = suavizar(&media_taero, ta, dt);
    if(out_torque_carga_nm)        *out_torque_carga_nm        = suavizar(&media_tcarga, tc, dt);
    if(out_torque_freio_nm)        *out_torque_freio_nm        = suavizar(&media_tfreio, tf, dt);
    if(out_velocidade_ponta_pa_ms) *out_velocidade_ponta_pa_ms = suavizar(&media_vponta, vp, dt);
    if(out_lambda)                 *out_lambda                 = suavizar(&media_lambda, lam, dt);
    if(out_tensao_v)               *out_tensao_v               = suavizar(&media_tensao, ten, dt);
    if(out_corrente_a)             *out_corrente_a             = suavizar(&media_corrente, cor, dt);
    if(out_temperatura_c)          *out_temperatura_c          = suavizar(&media_temp_disp, temperatura_atual, dt);

    /* ── PASSO 14: Mensagem de status ────────────────────────────────────
       Prioridade: alarme critico > alarme operacional > normal.
       Lida pelo LabVIEW via obter_textos().
    ─────────────────────────────────────────────────────────────────── */
    idx = (estado_atual >= 0 && estado_atual < N_EST) ? estado_atual : 0;
    if      (no_teto)
        snprintf(g_msg,256,"DISPARO: rotor no teto da simulacao (3x limite_rpm). Na pratica a turbina estaria destruida.");
    else if (out_alarme_cut_out        && *out_alarme_cut_out)
        snprintf(g_msg,256,"ALERTA: vento acima do limite de operacao. Retire a turbina de operacao.");
    else if (out_alarme_sobrevelocidade && *out_alarme_sobrevelocidade)
        snprintf(g_msg,256,"ALERTA: RPM acima do limite. Aumente o freio.");
    else if (out_alarme_ponta_pa_alta  && *out_alarme_ponta_pa_alta)
        snprintf(g_msg,256,"ALERTA: lambda alto. Velocidade da ponta critica.");
    else if (out_alarme_sobrecarga     && *out_alarme_sobrecarga)
        snprintf(g_msg,256,"ALERTA: sobrecarga eletrica. Reduza a carga.");
    else if (out_alarme_temperatura    && *out_alarme_temperatura)
        snprintf(g_msg,256,"ALERTA: temperatura elevada. Reduza a carga.");
    else if (out_alarme_freio_falhou   && *out_alarme_freio_falhou)
        snprintf(g_msg,256,"ALERTA: freio sem resposta. Falha mecanica.");
    else if (out_alarme_sensor         && *out_alarme_sensor)
        snprintf(g_msg,256,"ALERTA: falha no sensor de vento.");
    else if (out_alarme_gerador        && *out_alarme_gerador)
        snprintf(g_msg,256,"ALERTA: falha no gerador. Potencia reduzida 10%%.");
    else if (out_alarme_vento_baixo    && *out_alarme_vento_baixo)
        snprintf(g_msg,256,"Vento abaixo do cut-in. Sem geracao.");
    else
        snprintf(g_msg,256,"Operando normalmente | %s | t=%.1fs",
                 EST[idx], tempo_no_estado);
}
