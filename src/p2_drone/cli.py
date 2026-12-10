"""CLI de inspeção local; não contém comando de voo."""

import argparse
from importlib import metadata
import platform
import sys

from p2_drone.adapters.mock import MockBackend


def _version(distribution: str) -> str:
    try:
        return metadata.version(distribution)
    except metadata.PackageNotFoundError:
        return "não instalada"


def diagnose() -> int:
    print(f"Python: {platform.python_version()}")
    print(f"Executável: {sys.executable}")
    print(f"Plataforma: {platform.system()} {platform.machine()}")
    print(f"Ambiente virtual: {sys.prefix != sys.base_prefix}")
    for package in ("p2-drone", "PyYAML"):
        print(f"{package}: {_version(package)}")
    backend = MockBackend()
    print(f"Backend: MockBackend; {backend.connect().detail}")
    print("Capacidades: " + ", ".join(sorted(c.value for c in backend.capabilities().supported)))
    print(f"Pronto para voo: {backend.check_readiness().ready}")
    print(f"Posição: {backend.read_telemetry().position.quality.value}")
    backend.disconnect()
    print("Docker / ROS 2 / Gazebo / SDK DJI: não necessários; não acessados")
    print("Comandos físicos: nenhum")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="p2-drone", description="CORE-01: contratos e configuração, sem voo",
        epilog="Planejados, ainda não implementados: plan, simulate, monitor, replay, run.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("diagnose", help="diagnóstico Python e backend inerte")
    validate = commands.add_parser("validate-config", help="validar configuração da Questão 1")
    validate.add_argument("--config", required=True, help="caminho do arquivo YAML")
    args = parser.parse_args(argv)
    if args.command == "diagnose":
        return diagnose()
    # Importação tardia: diagnose continua útil mesmo se PyYAML estiver ausente.
    try:
        from p2_drone.core.config import ConfigError, load_square_config
    except ImportError as exc:
        print(f"Dependência ausente: {exc}. Reinstale o pacote no ambiente virtual.", file=sys.stderr)
        return 2
    try:
        config = load_square_config(args.config)
    except ConfigError as exc:
        print(f"Configuração inválida: {exc}", file=sys.stderr)
        return 2
    print(f"Configuração válida: {config.profile}")
    print(f"Rota: {' → '.join(config.route)}; altitude: {config.altitude_m:.2f} m; aresta: {config.edge_length_m:.2f} m")
    print(f"Permanência contínua: {config.dwell_s:g} s em A/B/C/D; sem segunda espera obrigatória em A")
    print("Limites de verificação: propostas de engenharia, sem aprovação docente comprovada")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
