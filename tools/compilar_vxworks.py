#!/usr/bin/env python3
"""
============================================================
  compilar_vxworks.py
  Automatiza a compilacao de codigo C para VxWorks/cRIO,
  substituindo o make.exe (que falha com erro de fork()
  em algumas maquinas Windows restritas).

  Roda os mesmos 4 passos do processo manual:
    1. Compila o .c -> .o
    2. Gera ctdt.c (tabela de construtores/destrutores)
    3. Compila ctdt.c -> ctdt.o
    4. Link final -> gera o .out

  Uso:
    python compilar_vxworks.py planta_eolica.c
    python compilar_vxworks.py planta_eolica.c --clean
============================================================
"""

import subprocess
import sys
import os
import shutil
import argparse

# ============================================================
# CONFIGURACAO — ajuste conforme sua instalacao
# ============================================================

# Caminho onde o toolchain foi extraido (pasta que contem "WindRiver\")
GCCPATH = r"C:\gccdist"

# Nao mude daqui pra baixo, a menos que sua estrutura seja diferente
WIND_BASE = GCCPATH + r"\WindRiver\vxworks-6.3"
GNU_BIN   = GCCPATH + r"\WindRiver\gnu\3.4.4-vxworks-6.3\x86-win32\bin"
SETUP_BIN = GCCPATH + r"\WindRiver\setup\x86-win32\bin"

# Versoes com barra normal (/), exigidas pelo compilador GNU
WIND_BASE_FWD = WIND_BASE.replace("\\", "/")

CFLAGS = [
    "-Os", "-fstrength-reduce", "-fno-builtin",
    "-fno-strict-aliasing", "-mlongcall",
]
CC_ARCH_SPEC = ["-mcpu=603", "-mstrict-align", "-mno-implicit-fp"]
DEFINES = [
    "-DCPU=PPC603", "-DTOOL_FAMILY=gnu", "-DTOOL=gnu", "-D_WRS_KERNEL",
]
INCLUDES = [
    f"-I{WIND_BASE_FWD}/target/h",
    f"-I{WIND_BASE_FWD}/target/h/wrn/coreip",
]

# ============================================================


CCPPC   = os.path.join(GNU_BIN, "ccppc.exe")
CPPPPC  = os.path.join(GNU_BIN, "c++ppc.exe")
NMPPC   = os.path.join(GNU_BIN, "nmppc.exe")
TCLSH   = os.path.join(SETUP_BIN, "tclsh.exe")
MUNCH   = os.path.join(WIND_BASE, "host", "resource", "hutils", "tcl", "munch.tcl")
LINK_OUT = os.path.join(WIND_BASE, "target", "h", "tool", "gnu", "ldscripts", "link.OUT")


def montar_ambiente():
    """Prepara o ambiente. Mesmo usando caminhos absolutos para os
    executaveis, o SystemRoot precisa estar presente no environment
    ou o Windows falha ao carregar DLLs basicas do proprio compilador."""
    env = os.environ.copy()
    env["WIND_BASE"] = WIND_BASE
    env["PATH"] = f"{GNU_BIN};{SETUP_BIN};" + env.get("PATH", "")
    return env


def checar_toolchain():
    """Confere se os executaveis necessarios existem antes de comecar,
    usando caminho absoluto (nao depende de busca em PATH)."""
    faltando = [p for p in (CCPPC, CPPPPC, NMPPC, TCLSH, MUNCH, LINK_OUT) if not os.path.isfile(p)]
    if faltando:
        print("ERRO: nao encontrei os seguintes arquivos do toolchain:")
        for f in faltando:
            print(f"  - {f}")
        print("\nConfira a variavel GCCPATH no topo deste script.")
        print("Ela deve apontar para a pasta que contem 'WindRiver\\' diretamente")
        print("(sem 'gccdist' duplicado dentro dela).")
        sys.exit(1)


def rodar(cmd, descricao, env, cwd):
    """Executa um comando e mostra saida em caso de erro."""
    print(f"\n[{descricao}]")
    print(" ".join(cmd))
    resultado = subprocess.run(
        cmd, cwd=cwd, env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True,
    )
    if resultado.stdout.strip():
        print(resultado.stdout)
    if resultado.returncode != 0:
        print(f"\n*** FALHOU: {descricao} (codigo {resultado.returncode}) ***")
        sys.exit(resultado.returncode)
    print(f"OK: {descricao}")


def compilar(fonte_c, cpp=False):
    if not os.path.isfile(fonte_c):
        print(f"ERRO: arquivo nao encontrado: {fonte_c}")
        sys.exit(1)

    pasta_projeto = os.path.dirname(os.path.abspath(fonte_c)) or "."
    nome_base = os.path.splitext(os.path.basename(fonte_c))[0]
    obj_dir = os.path.join(pasta_projeto, "PPC603gnu")
    os.makedirs(obj_dir, exist_ok=True)

    env = montar_ambiente()
    checar_toolchain()

    compilador = CPPPPC if cpp else CCPPC
    obj_file = os.path.join("PPC603gnu", f"{nome_base}.o")
    out_file = os.path.join("PPC603gnu", f"{nome_base}.out")

    # 1. Compila o .c/.cpp -> .o
    cmd1 = (
        [compilador] + CFLAGS + CC_ARCH_SPEC
        + ["-ansi", "-Wall", "-MD", "-MP"] + INCLUDES + DEFINES
        + ["-o", obj_file, "-c", os.path.basename(fonte_c)]
    )
    rodar(cmd1, f"Compilando {os.path.basename(fonte_c)} -> {obj_file}", env, pasta_projeto)

    # 2. Gera ctdt.c (via nmppc | tclsh munch.tcl)
    print(f"\n[Gerando ctdt.c]")
    nm_proc = subprocess.run(
        [NMPPC, obj_file], cwd=pasta_projeto, env=env,
        stdout=subprocess.PIPE, text=True,
    )
    if nm_proc.returncode != 0:
        print("*** FALHOU: nmppc ***")
        print(nm_proc.stdout)
        sys.exit(1)

    ctdt_path = os.path.join(pasta_projeto, "ctdt.c")
    with open(ctdt_path, "w") as f:
        munch_proc = subprocess.run(
            [TCLSH, MUNCH, "-c", "ppc"],
            input=nm_proc.stdout, cwd=pasta_projeto, env=env,
            stdout=f, stderr=subprocess.PIPE, text=True,
        )
    if munch_proc.returncode != 0:
        print("*** FALHOU: munch.tcl ***")
        print(munch_proc.stderr)
        sys.exit(1)
    print("OK: ctdt.c gerado")

    # 3. Compila ctdt.c -> ctdt.o
    cmd3 = (
        [compilador] + CFLAGS + CC_ARCH_SPEC
        + ["-fdollars-in-identifiers", "-Wall"] + INCLUDES + DEFINES
        + ["-o", "ctdt.o", "-c", "ctdt.c"]
    )
    rodar(cmd3, "Compilando ctdt.c -> ctdt.o", env, pasta_projeto)

    # 4. Link final -> .out
    link_script = f"{WIND_BASE_FWD}/target/h/tool/gnu/ldscripts/link.OUT"
    cmd4 = [
        compilador, "-r", "-nostdlib", "-Wl,-X",
        "-T", link_script,
        "-o", out_file, obj_file, "ctdt.o",
    ]
    rodar(cmd4, f"Link final -> {out_file}", env, pasta_projeto)

    # limpeza dos arquivos intermediarios
    for tmp in ("ctdt.c", "ctdt.o"):
        caminho = os.path.join(pasta_projeto, tmp)
        if os.path.isfile(caminho):
            os.remove(caminho)

    print(f"\n{'='*60}")
    print(f"SUCESSO: {os.path.join(pasta_projeto, out_file)}")
    print(f"{'='*60}")
    print("\nProximo passo: envie esse .out por FTP (modo binario)")
    print("para /ni-rt/system/ no cRIO.")


def limpar(fonte_c):
    pasta_projeto = os.path.dirname(os.path.abspath(fonte_c)) or "."
    obj_dir = os.path.join(pasta_projeto, "PPC603gnu")
    if os.path.isdir(obj_dir):
        shutil.rmtree(obj_dir)
        print(f"Removido: {obj_dir}")
    for tmp in ("ctdt.c", "ctdt.o"):
        caminho = os.path.join(pasta_projeto, tmp)
        if os.path.isfile(caminho):
            os.remove(caminho)
            print(f"Removido: {caminho}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Compila um arquivo .c ou .cpp para VxWorks (.out), sem depender do make.exe."
    )
    parser.add_argument("fonte", help="Arquivo .c ou .cpp a compilar (ex: planta_eolica.c)")
    parser.add_argument("--cpp", action="store_true", help="Compilar como C++ (usa c++ppc em vez de ccppc)")
    parser.add_argument("--clean", action="store_true", help="Apaga PPC603gnu/ e arquivos temporarios")
    args = parser.parse_args()

    if args.clean:
        limpar(args.fonte)
    else:
        compilar(args.fonte, cpp=args.cpp)
