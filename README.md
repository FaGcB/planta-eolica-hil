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

O mesmo arquivo-fonte gera dois alvos: uma biblioteca para o VxWorks do CompactRIO (`.out`)
e uma DLL para Windows (testes no PC com LabVIEW).

## Conteúdo

| Pasta/arquivo | Descrição |
|---|---|
| `src/planta_eolica.c`, `src/planta_eolica.h` | Modelo da planta (C puro, sem estruturas) e a interface das funções |
| `dados/parametros.txt` | Parâmetros físicos que podem ser carregados em tempo de execução |
| `build/planta_eolica.def` | Lista de funções exportadas da DLL |
| `build/build_windows.bat` | Gera a DLL de 32 bits com MinGW |
| `tools/compilar_vxworks.py` | Gera o `.out` para o cRIO (VxWorks 6.3, PowerPC) |
| `exemplo/teste_planta.c` | Programa de teste no PC, sem LabVIEW |

## Interface da planta

Todas as funções retornam `void` (exceto `carregar_parametros_arquivo`, que retorna `int`).
A documentação completa de cada função está em `src/planta_eolica.h`.

| Função | Uso |
|---|---|
| `inicializar_planta()` | Chamar uma vez antes do laço principal |
| `resetar_planta()` | Volta ao estado de parada |
| `carregar_parametros_arquivo(caminho)` | Lê `parametros.txt`; se falhar, valem os valores compilados |
| `obter_status_parametros_arquivo(...)`, `obter_parametros_ativos(...)` | Consulta dos parâmetros em uso |
| `obter_textos(nome_estado, mensagem)` | Textos do estado atual |
| `simular_planta(...)` | Avança a simulação em `dt` segundos: **14 entradas** (por valor) e **37 saídas** (por ponteiro) |

Entradas de `simular_planta`: cenário, início da sequência, reset, vento medido, direção do vento,
posição da nacele, ângulo da pá, carga, freio, quatro falhas injetáveis (sensor de vento, sensor de rpm,
freio, gerador) e `dt`. As saídas incluem estado, vento no rotor, erro de *yaw*, potências, rotação,
torques, tensão, corrente, temperatura, alarmes e as posições reais de pá, nacele, carga e freio.

Cenários (`cenario`): 0 = parada; 1 a 12 = vento fraco, médio, forte, rajada acima do *cut-out*,
falha de frenagem, sobrecarga, falha do sensor de vento, rampa, gerador avariado, temperatura
ambiente elevada, pá travada e degraus de vento. O modo sequência (`iniciar_sequencia`) executa
S1 até o último, 20 s em cada.

### Regras para chamar a biblioteca no LabVIEW

Confirmadas por teste no LabVIEW 2014 (32 bits):

1. Entradas com *Pass = Value* e saídas com *Pass = Pointer to Value*.
2. A ordem dos parâmetros no *Call Library Function Node* deve ser idêntica à do `.h`.
3. Execução em *Run in UI thread*.
4. Não usar estruturas como parâmetros: causam falha.
5. Chamar `simular_planta` com `dt` fixo de 0,05 s. O `dt` é uma entrada, não o tempo medido: se o laço atrasar, a simulação anda mais devagar que o tempo real.

## Como compilar

### 1. Teste rápido no PC (Linux, macOS ou MinGW), sem LabVIEW

```bash
gcc -std=c99 -O2 -Wall -o teste_planta exemplo/teste_planta.c src/planta_eolica.c -lm
./teste_planta 2 60        # cenário 2, 60 s; imprime CSV
```

Atenção: o teste não tem controlador. Com carga, freio e pá em zero, a rotação sobe
sem limite. Serve só para conferir que a planta compila e responde.

### 2. DLL para Windows (LabVIEW no PC)

Requer MinGW com `gcc` no PATH. Na raiz do repositório:

```bat
build\build_windows.bat
```

Equivale a:

```bat
gcc -std=c99 -O2 -m32 -shared -static-libgcc -o planta_eolica.dll src\planta_eolica.c build\planta_eolica.def -lm
```

A DLL precisa ser de 32 bits para o LabVIEW de 32 bits.

### 3. Arquivo `.out` para o CompactRIO (VxWorks 6.3, PowerPC)

O `make.exe` do toolchain falha com erro de `fork()` em algumas máquinas Windows restritas.
Por isso `tools/compilar_vxworks.py` executa os mesmos quatro passos à mão: compila o `.c`
para `.o`, gera `ctdt.c` (tabela de construtores e destrutores), compila `ctdt.c` e faz o *link* final.

**Requisitos**

- Python 3 no Windows.
- O toolchain GNU 3.4.4 do VxWorks 6.3 para o cRIO, distribuído pela National Instruments.
  Ele **não** está neste repositório porque é software de terceiros com licença própria.
  Extraia em uma pasta sem espaços, por exemplo `C:\gccdist`.

**Passos**

1. Abra `tools/compilar_vxworks.py` e ajuste `GCCPATH` para a pasta que contém `WindRiver\`
   (por exemplo, `C:\gccdist`).
2. Rode, a partir da pasta `src`:

   ```bat
   python ..\tools\compilar_vxworks.py planta_eolica.c
   ```

3. O resultado fica em `src\PPC603gnu\planta_eolica.out`. Para apagar os arquivos intermediários:
   `python ..\tools\compilar_vxworks.py planta_eolica.c --clean`.
4. Envie o `.out` por FTP em **modo binário** para `/ni-rt/system/` no cRIO.
5. No `PlantaEolica.vi`, aponte o *Call Library Function Node* para o `.out`.

Flags usadas (VxWorks 6.3): `-Os -fstrength-reduce -fno-builtin -fno-strict-aliasing -mlongcall`,
`-mcpu=603 -mstrict-align -mno-implicit-fp`, `-DCPU=PPC603 -DTOOL_FAMILY=gnu -DTOOL=gnu -D_WRS_KERNEL`.

## Parâmetros

`dados/parametros.txt` define diâmetro do rotor, densidade do ar, $C_p$, eficiência do gerador,
inércia, atrito, limites de rotação, corrente, temperatura e $\lambda$, velocidades de *cut-in*, nominal e de
*cut-out*, alturas de medição (10 m) e do rotor (80 m) e rugosidade ($n = 0{,}14$). O arquivo é lido por
`carregar_parametros_arquivo`; se a leitura falhar, valem os padrões compilados e
`obter_status_parametros_arquivo` informa o resultado.

## Resumo do modelo e limitações

- Vento no rotor pela lei de potência, com turbulência de Ornstein-Uhlenbeck e picos esporádicos de sensor.
- Potência mecânica com $C_p$ **constante** e fatores de pá e de *yaw*; dinâmica do rotor por Euler explícito (`dt` = 50 ms).
- Tensão proporcional à rotação (0,46 V/rpm, hipótese de projeto) e corrente como equivalente monofásico.
- Pá (4°/s), nacele (1,5°/s) e filtros de saída com taxas limitadas.

Limitações conhecidas, discutidas no TCC: o $C_p$ constante superestima a potência em vento
alto e gera picos de rotação irreais em algumas condições iniciais (por exemplo, cenário 4 partindo
com as pás em 0°); o tempo de execução e o *jitter* do laço no cRIO ainda não foram medidos
quantitativamente.

## Como citar

```bibtex
@misc{corra_planta_eolica,
  author       = {Corrá, Fernando Augusto Gomes},
  title        = {Planta eólica didática para teste de controladores ({HIL}): código-fonte e instruções de compilação},
  year         = {2026},
  howpublished = {\url{https://github.com/USUARIO/REPOSITORIO}},
  note         = {Acesso em: DATA}
}
```

## Licença

A definir pelo autor.
