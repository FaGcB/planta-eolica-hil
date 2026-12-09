# Bancada didática HIL para simulação e controle de uma turbina eólica

Modelo em C de uma turbina eólica de 1,5 MW, usado como planta simulada em uma bancada
*Hardware-in-the-Loop* para ensino de automação industrial. A planta roda em um
CompactRIO (cRIO-9024) e troca sinais de ±10 V e 24 V com um Controlador Modicon M262,
que fecha a malha de controle. Um painel LabVIEW (`Dashboard.vi`) no PC apenas supervisiona.

Este repositório acompanha o Trabalho de Conclusão de Curso de Fernando Augusto Gomes Corrá
(Engenharia Elétrica, Escola Politécnica da USP; orientador: Prof. Eduardo Lorenzetti Pellini).

```
 PC (Dashboard.vi)  <-- Shared Variables (Ethernet) -->  cRIO-9024 (planta_eolica.out, ciclo de 50 ms)
                                                              ^
                                                              |  sinais de ±10 V e 24 V
                                                              v
                                                    Controlador Modicon M262 (controle)
```

O mesmo arquivo-fonte gera dois alvos: uma DLL para Windows (testes no PC com LabVIEW)
e uma biblioteca para o VxWorks do CompactRIO (`.out`).

---

## Por onde começar

Escolha até onde você quer chegar. Cada etapa só depende das anteriores.

| Etapa | O que você consegue | Precisa de | Tempo |
|---|---|---|---|
| [1. Testar o modelo no PC](#etapa-1--testar-o-modelo-no-pc) | Ver a planta respondendo, em CSV | Um compilador C (`gcc`) | ~10 min |
| [2. Rodar no LabVIEW do PC](#etapa-2--rodar-no-labview-do-pc) | Planta simulada no LabVIEW, sem hardware | MinGW 32 bits e LabVIEW 32 bits | ~1 h |
| [3. Rodar no CompactRIO](#etapa-3--rodar-no-compactrio) | Planta em tempo real no cRIO | cRIO-9024 e o toolchain VxWorks da NI | ~meio dia |
| [4. Fechar a malha com o CLP](#etapa-4--fechar-a-malha-com-o-clp) | Bancada HIL completa | Modicon M262 e a fiação de ±10 V / 24 V | depende da fiação |

Se você só quer entender o modelo, faça a etapa 1 e leia [Como o modelo funciona](#como-o-modelo-funciona).

---

## O que tem no repositório

| Pasta/arquivo | Para que serve |
|---|---|
| `src/planta_eolica.c` | O modelo da planta (C puro, sem estruturas na interface) |
| `src/planta_eolica.h` | A interface das funções, com instruções de configuração no LabVIEW para cada uma |
| `dados/parametros.txt` | Parâmetros físicos da turbina, lidos com o programa rodando |
| `exemplo/teste_planta.c` | Programa de teste no PC, sem LabVIEW (etapa 1) |
| `build/build_windows.bat`, `build/planta_eolica.def` | Geram a DLL de 32 bits (etapa 2) |
| `tools/compilar_vxworks.py` | Gera o `.out` para o cRIO (etapa 3) |

Os VIs do LabVIEW (`PlantaEolica.vi`, `Dashboard.vi`) e o programa do M262 **não** estão neste
repositório. As etapas 2 a 4 descrevem como montá-los a partir da interface da biblioteca.

---

## Etapa 1 — Testar o modelo no PC

**Você vai precisar de:** um compilador C. Qualquer `gcc` serve (Linux, macOS, WSL ou MinGW no Windows).
No Windows, o jeito mais simples é instalar o [MSYS2](https://www.msys2.org/) e, no terminal *UCRT64*,
rodar `pacman -S mingw-w64-ucrt-x86_64-gcc`.

1. Clone o repositório:

   ```bash
   git clone https://github.com/FaGcB/planta-eolica-hil.git
   cd planta-eolica-hil
   ```

2. Compile o programa de teste:

   ```bash
   gcc -std=c99 -O2 -Wall -o teste_planta exemplo/teste_planta.c src/planta_eolica.c -lm
   ```

3. Rode um cenário (aqui, o cenário 2 por 60 s):

   ```bash
   ./teste_planta 2 60
   ```

**Como saber se deu certo:** sai um CSV com uma linha por segundo, começando por
`t_s,estado,vento_rotor_ms,rpm,...`. A coluna `estado` vale `2` e o vento fica perto de 10,7 m/s
(8 m/s medidos a 10 m, corrigidos para 80 m).

> O teste **não tem controlador**: carga, freio e pá ficam em zero, então a rotação sobe sem limite.
> Isso é esperado. Serve só para conferir que a planta compila e responde.

Para salvar e abrir numa planilha: `./teste_planta 2 60 > saida.csv`.

---

## Etapa 2 — Rodar no LabVIEW do PC

**Você vai precisar de:** LabVIEW **32 bits** (testado no 2014) e MinGW com `gcc` de 32 bits
no `PATH`. A DLL tem que ser de 32 bits porque o LabVIEW é de 32 bits.

1. Na raiz do repositório, gere a DLL:

   ```bat
   build\build_windows.bat
   ```

   Ele roda `gcc -std=c99 -O2 -m32 -shared -static-libgcc -o planta_eolica.dll src\planta_eolica.c build\planta_eolica.def -lm`
   e lista as funções exportadas. **Deu certo se** aparecerem `inicializar_planta`, `simular_planta`,
   `obter_textos` e as demais.

2. No LabVIEW, monte o VI em três partes (uma *Flat Sequence* resolve):

   | Momento | Chamada |
   |---|---|
   | Antes do laço | `inicializar_planta()` e, em seguida, `carregar_parametros_arquivo("...\dados\parametros.txt")` |
   | Dentro do laço, a cada 50 ms | `simular_planta(...)` com `dt = 0.05`, e depois `obter_textos(...)` |
   | Botão de recarregar (opcional) | `carregar_parametros_arquivo(...)` de novo |

   A ordem importa: `inicializar_planta()` volta os parâmetros aos padrões, então chame-a **antes** de carregar o arquivo.

3. Configure cada *Call Library Function Node* seguindo estas regras, confirmadas por teste:

   1. Entradas com *Pass = Value*; saídas com *Pass = Pointer to Value*.
   2. A ordem dos parâmetros deve ser **idêntica** à do `src/planta_eolica.h`. O `.h` traz,
      para cada função, a lista numerada com tipo e modo de passagem.
   3. *Run in UI thread* (nunca *Run in any thread*).
   4. Nada de *clusters* ou estruturas como parâmetro: travam a DLL.
   5. `dt` fixo de 0,05 s. O `dt` é uma entrada, não o tempo medido: se o laço atrasar,
      a simulação anda mais devagar que o tempo real.

**Como saber se deu certo:** com `cenario = 1` e `iniciar_sequencia = 0`, o texto do estado
(saída de `obter_textos`) mostra `S1 - vento fraco` e `out_vento_rotor_ms` fica perto de 4 m/s.

---

## Etapa 3 — Rodar no CompactRIO

**Você vai precisar de:** um cRIO-9024 (VxWorks 6.3, PowerPC), Python 3 no Windows e o
toolchain GNU 3.4.4 do VxWorks 6.3 para cRIO, distribuído pela National Instruments.
O toolchain **não** está neste repositório porque é software de terceiros com licença própria.

1. Extraia o toolchain numa pasta **sem espaços**, por exemplo `C:\gccdist`
   (ela deve conter a pasta `WindRiver\`).
2. Abra `tools/compilar_vxworks.py` e ajuste `GCCPATH` para essa pasta.
3. A partir da pasta `src`, compile:

   ```bat
   cd src
   python ..\tools\compilar_vxworks.py planta_eolica.c
   ```

   **Deu certo se** aparecer `src\PPC603gnu\planta_eolica.out`. Para apagar os intermediários:
   `python ..\tools\compilar_vxworks.py planta_eolica.c --clean`.

4. Envie o `.out` e o `parametros.txt` por FTP para `/ni-rt/system/` no cRIO.
   Use **modo binário** para o `.out`: em modo texto o arquivo chega corrompido.
5. No VI que roda no cRIO (`PlantaEolica.vi`), aponte o *Call Library Function Node* para o `.out`
   e o caminho do `carregar_parametros_arquivo` para o `parametros.txt` no cRIO. As regras da etapa 2 continuam valendo.

Por que um script em Python e não o `make`: o `make.exe` do toolchain falha com erro de `fork()`
em algumas máquinas Windows. O script executa os mesmos quatro passos à mão
(compila o `.c`, gera `ctdt.c`, compila `ctdt.c` e faz o *link*) com as flags do VxWorks 6.3:
`-Os -fstrength-reduce -fno-builtin -fno-strict-aliasing -mlongcall -mcpu=603 -mstrict-align -mno-implicit-fp`.

---

## Etapa 4 — Fechar a malha com o CLP

A planta só simula; quem controla é o Modicon M262. No cRIO, o VI faz a ponte entre a biblioteca e as E/S:

| Sentido | Sinal | Na biblioteca |
|---|---|---|
| CLP → cRIO | Ângulo da pá, posição da nacele, carga, freio | Entradas `angulo_pa_graus`, `posicao_nacele_graus`, `carga_pu`, `freio_pu` de `simular_planta` |
| cRIO → CLP | Vento medido, direção do vento, rotação, potência, temperatura e alarmes | Saídas `out_vento_rotor_ms`, `out_direcao_vento_graus`, `out_rpm`, `out_potencia_eletrica_w`, `out_temperatura_c`, `out_alarme_*` |

Os sinais analógicos usam ±10 V e os digitais, 24 V. Defina a escala de cada um (por exemplo,
0 a 10 V = 0 a 90° de pá) igual no VI do cRIO e no programa do CLP.

O controlador precisa fazer, no mínimo:
- **Partida e parada:** a planta não faz *cut-in* nem *cut-out* sozinha. Acima do *cut-out* ela só acende o alarme.
- **Limitar a potência** com a pá e a carga acima do vento nominal.
- **Alinhar a nacele** com a direção do vento (*yaw*).
- **Filtrar a leitura do vento:** ela traz picos de sensor de propósito.

---

## Parâmetros

`dados/parametros.txt` usa uma linha `chave=valor` por parâmetro. Linhas vazias e linhas começando
com `#` são ignoradas, e chave ausente fica com o valor padrão. Se o arquivo não for lido, valem os
padrões compilados; `obter_status_parametros_arquivo` diz o que aconteceu.

| Chave | Padrão | Unidade | O que é |
|---|---|---|---|
| `diametro_rotor_m` | 77 | m | Diâmetro do rotor |
| `densidade_ar` | 1,2256 | kg/m³ | Densidade do ar |
| `cp` | 0,4 | – | Modelo 1: $C_p$ **máximo** da curva (a curva é escalada para ter este pico). Modelo 0: $C_p$ constante. Limitado ao de Betz, 0,593 |
| `eficiencia_gerador` | 0,92 | – | Eficiência do gerador |
| `inercia` | 500 | kg·m² | Inércia vista no eixo do gerador |
| `atrito` | 2 | N·m·s/rad | Atrito viscoso |
| `limite_rpm` | 1800 | rpm | Alarme de sobrevelocidade (gerador) |
| `limite_temperatura` | 80 | °C | Alarme de temperatura |
| `limite_corrente` | 3000 | A | Alarme de sobrecorrente |
| `limite_lambda` | 10 | – | Alarme de velocidade de ponta |
| `cut_in_ms` | 3 | m/s | Abaixo disso: alarme de vento baixo (vento no rotor) |
| `velocidade_nominal_ms` | 12 | m/s | Informativo; não entra nos cálculos |
| `cut_out_ms` | 25 | m/s | Acima disso: alarme de *cut-out* (vento no rotor) |
| `potencia_nominal_w` | 1 500 000 | W | Potência nominal |
| `temperatura_ambiente` | 25 | °C | Temperatura ambiente |
| `altura_medicao_m` | 10 | m | Altura do anemômetro |
| `altura_rotor_m` | 80 | m | Altura do cubo |
| `rugosidade_n` | 0,14 | – | Expoente da lei de potência do vento |
| `modelo_cp` | 1 | – | `1` = $C_p(\lambda, \beta)$ de Heier (recomendado); `0` = $C_p$ constante, o modelo usado no TCC |
| `semente` | 0 | – | Semente do ruído: `0` muda a cada execução; qualquer valor `> 0` repete a mesma sequência |

**Ensaios repetíveis:** com `semente=42` (ou outro valor positivo), a turbulência e os picos de sensor
são os mesmos a cada execução e a cada *reset*. Use isso para comparar dois controladores nas mesmas condições.

---

## Cenários

`cenario` escolhe o ambiente; `iniciar_sequencia = 1` percorre S1 a S12, 20 s em cada.
Os ventos abaixo são medidos a 10 m; no rotor (80 m) ficam cerca de 34% maiores.

| Nº | Cenário | O que acontece |
|---|---|---|
| 0 | Parada | Sem vento |
| 1 | Vento fraco | 3 m/s, direção 180° |
| 2 | Vento médio | 8 m/s; a direção fica 120 s em 180°, gira até 0°/360°, fica 120 s e volta |
| 3 | Vento forte | 15 m/s; a direção salta para 225° aos 10 s |
| 4 | Rajada perigosa | 25 m/s, acima do *cut-out*; a direção gira 90° em 20 s |
| 5 | Falha no freio | 18 m/s; o freio responde só 15% |
| 6 | Sobrecarga elétrica | 10 m/s; a rede impõe carga de 130% |
| 7 | Falha do sensor de vento | 10 m/s; a leitura de vento vai a zero, mas a turbina continua recebendo vento |
| 8 | Rampa de vento | 2 → 12 m/s a 0,5 m/s²; direção deriva de 150° para 210° |
| 9 | Gerador falho | 14 m/s; potência elétrica cai a 10% |
| 10 | Temperatura ambiente alta | 10 m/s; ambiente a 45 °C |
| 11 | Pá travada | 16 m/s; a pá trava no ângulo em que estava |
| 12 | Vento em degraus | 3, 8, 15 e 22 m/s, 5 s cada, com a direção mudando junto |

---

## Como o modelo funciona

A cada chamada, `simular_planta` avança `dt` segundos:

1. **Vento real e vento medido.** O vento do cenário recebe turbulência (processo de Ornstein-Uhlenbeck,
   rajadas de ~3 s) e é corrigido para a altura do rotor pela lei de potência. Esse é o **vento real**,
   que move a turbina. O **vento medido**, que o controlador lê em `out_vento_rotor_ms`, é o vento real
   mais picos raros de sensor, ou zero se o sensor falhou. Picos e falhas de sensor não mudam a física.
2. **Potência**, com $C_p$ dependente de $\lambda$ e do ângulo da pá $\beta$ (`modelo_cp=1`, aproximação de Heier):

   $$P = \tfrac12 \rho A v^3 \, C_p(\lambda, \beta) \cos^2(\text{erro de yaw})$$

   $$C_p = 0{,}5176\left(\tfrac{116}{\lambda_i} - 0{,}4\beta - 5\right)e^{-21/\lambda_i} + 0{,}0068\,\lambda \qquad \tfrac{1}{\lambda_i} = \tfrac{1}{\lambda + 0{,}08\beta} - \tfrac{0{,}035}{\beta^3 + 1}$$

   A curva é escalada para que o pico seja o `cp` do arquivo (0,4 por padrão), e fica limitada entre zero e o limite de Betz.
   A potência cai sozinha quando $\lambda$ se afasta do ótimo, e o efeito da pá vem de dentro da curva.
   Com `modelo_cp=0` volta o modelo do TCC: $C_p$ constante vezes $\cos(\beta)$.
3. **Rotor:** $J\,\dot\omega = T_\text{aero} - T_\text{carga} - T_\text{freio} - T_\text{atrito}$, integrado por Euler.
   No modelo 1, $T_\text{aero}$ vem do coeficiente de torque $C_q = C_p/\lambda$, que não diverge com o rotor parado;
   nos dois modelos ele é limitado por $C_{q,\max} = 0{,}12$.
4. **Elétrica:** tensão proporcional à rotação (0,46 V/rpm, 690 V a 1500 rpm) e corrente como equivalente monofásico.
5. **Térmica:** aquecimento por $I^2$ e pela carga, resfriamento proporcional à diferença para o ambiente.
6. **Atuadores com velocidade máxima:** pá 4°/s, nacele 1,5°/s, carga 0,5 pu/s e freio 1 pu/s.
   Os comandos do CLP nunca chegam de uma vez.

As saídas de exibição passam por um filtro de 0,5 s; a física interna usa os valores instantâneos.

### Limitações conhecidas

- **Com `modelo_cp=0` (o modelo do TCC)**, o $C_p$ constante superestima a potência em vento alto: o controlador
  precisa de 60° a 80° de pá para segurar 1,5 MW. Com o rotor parado, o torque de partida chega a 20 vezes o
  nominal do gerador, e o rotor vai ao teto da simulação (5400 rpm) em poucos segundos, por exemplo no cenário 4
  partindo com as pás em 0°. O `modelo_cp=1` resolve os dois: a pá fica entre 18° e 34° em vento forte, a partida
  é suave e, com controlador, o pico no cenário 4 cai para cerca de 1000 rpm.
- **Sem controlador, a turbina ainda dispara** em vento forte, também no modelo 1. Isso é físico: um rotor sem carga
  e com a pá em 0° acelera até a velocidade de disparo. Ao bater no teto da simulação (3 × `limite_rpm`), a mensagem
  de status passa a ser "DISPARO".
- O tempo de execução e o *jitter* do laço no cRIO ainda não foram medidos quantitativamente.

---

## Problemas comuns

| Sintoma | Causa provável |
|---|---|
| LabVIEW fecha ao chamar a DLL | Parâmetro fora da ordem do `.h`, saída com *Pass = Value*, *cluster* como parâmetro ou *Run in any thread* |
| Erro ao carregar a biblioteca no LabVIEW | DLL de 64 bits num LabVIEW de 32 bits; gere de novo com `-m32` |
| `make.exe` falha com erro de `fork()` | Use `tools/compilar_vxworks.py` |
| O `.out` não carrega no cRIO | Arquivo enviado por FTP em modo texto; reenvie em modo binário |
| Parâmetros do arquivo não valem | `inicializar_planta()` foi chamada depois de `carregar_parametros_arquivo()`; inverta a ordem |
| A simulação anda mais devagar que o relógio | O laço está atrasando; o `dt` é fixo e não acompanha o tempo real |
| Rotação sobe sem parar no teste do PC | Esperado: o `teste_planta` não tem controlador |
| Mensagem "DISPARO" e rotação em 3 × `limite_rpm` | O rotor chegou ao teto da simulação: o controlador não freou nem embandeirou a pá a tempo |
| Resultados diferentes dos do TCC | O TCC usou `modelo_cp=0`; ponha essa linha no `parametros.txt` para reproduzi-los |

---

## Como citar

```bibtex
@misc{corra_planta_eolica,
  author       = {Corrá, Fernando Augusto Gomes},
  title        = {Planta eólica didática para teste de controladores ({HIL}): código-fonte e instruções de compilação},
  year         = {2026},
  howpublished = {\url{https://github.com/FaGcB/planta-eolica-hil}},
  note         = {Acesso em: DATA}
}
```

## Licença

[MIT](LICENSE): uso livre, inclusive comercial, para copiar, modificar e redistribuir,
desde que o aviso de copyright e a licença acompanhem as cópias. O software é fornecido sem garantia.
