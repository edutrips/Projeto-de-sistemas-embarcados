"""CLI de inspeção local; não contém comando de voo."""

import argparse
import csv
from importlib import metadata
import platform
import sys
from pathlib import Path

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
        prog="p2-drone", description="Planejamento e contratos, sem execução de voo",
        epilog="Planejados, ainda não implementados: simulate, monitor, replay, run.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("diagnose", help="diagnóstico Python e backend inerte")
    validate = commands.add_parser("validate-config", help="validar configuração da Questão 1")
    validate.add_argument("--config", required=True, help="caminho do arquivo YAML")
    plan = commands.add_parser("plan", help="gerar referências matemáticas da Questão 1")
    plan.add_argument("--config", required=True, help="caminho do arquivo YAML")
    plan.add_argument("--frequency", type=float, help="frequência de amostragem em Hz; padrão do perfil")
    plan.add_argument("--output", help="exportar as amostras para CSV")
    args = parser.parse_args(argv)
    if args.command == "diagnose":
        return diagnose()
    try:
        from p2_drone.core.config import ConfigError, load_square_config
    except ImportError as exc:
        print(f"Dependência ausente: {exc}. Reinstale o pacote no ambiente virtual.", file=sys.stderr)
        return 2
    # Importação tardia: diagnose continua útil mesmo se PyYAML estiver ausente.
    try:
        config = load_square_config(args.config)
    except ConfigError as exc:
        print(f"Configuração inválida: {exc}", file=sys.stderr)
        return 2
    if args.command == "plan":
        from p2_drone.trajectory import generate_square_trajectory

        try:
            trajectory = generate_square_trajectory(config, frequency_hz=args.frequency)
            if args.output:
                _write_trajectory_csv(args.output, trajectory)
        except (OSError, ValueError) as exc:
            print(f"Falha ao gerar plano: {exc}", file=sys.stderr)
            return 2
        _print_plan(trajectory)
        if args.output:
            print(f"CSV exportado: {args.output} ({len(trajectory.samples)} amostras)")
        print("Referência matemática nominal; não é comprovação de voo nem comando de hardware")
        return 0
    print(f"Configuração válida: {config.profile}")
    print(f"Rota: {' → '.join(config.route)}; altitude: {config.altitude_m:.2f} m; aresta: {config.edge_length_m:.2f} m")
    print(f"Permanência contínua: {config.dwell_s:g} s em A/B/C/D; sem segunda espera obrigatória em A")
    print("Limites de verificação: propostas de engenharia, sem aprovação docente comprovada")
    return 0


def _print_plan(trajectory) -> None:
    """Resumo legível sem despejar todas as amostras."""
    print("Segmentos planejados:")
    for segment in trajectory.segments:
        start = segment.start
        end = segment.end
        suffix = f"; permanência nominal em {segment.vertex}" if segment.vertex else ""
        print(
            f"  {segment.segment_id} [{segment.kind.value}]: "
            f"({start.x:g}, {start.y:g}, {start.z:g}) → "
            f"({end.x:g}, {end.y:g}, {end.z:g}) m; "
            f"{segment.duration_s:g} s{suffix}"
        )
    print(f"Duração total nominal: {trajectory.duration_s:g} s")
    print(f"Distância horizontal: {trajectory.horizontal_distance_m:g} m")
    print(
        f"Permanências nominais: {trajectory.nominal_hover_segments} × "
        f"{trajectory.nominal_hover_duration_s / trajectory.nominal_hover_segments:g} s = "
        f"{trajectory.nominal_hover_duration_s:g} s"
    )


def _write_trajectory_csv(path: str, trajectory) -> None:
    fields = (
        "timestamp_s", "clock_id", "segment_id", "segment_kind", "nominal_dwell",
        "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps",
        "ax_mps2", "ay_mps2", "az_mps2",
    )
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for sample in trajectory.samples:
            writer.writerow({
                "timestamp_s": f"{sample.timestamp.seconds:.12g}",
                "clock_id": sample.timestamp.clock_id,
                "segment_id": sample.segment_id,
                "segment_kind": sample.kind.value,
                "nominal_dwell": str(sample.nominal_dwell).lower(),
                "x_m": f"{sample.position.x:.12g}",
                "y_m": f"{sample.position.y:.12g}",
                "z_m": f"{sample.position.z:.12g}",
                "vx_mps": f"{sample.velocity.x:.12g}",
                "vy_mps": f"{sample.velocity.y:.12g}",
                "vz_mps": f"{sample.velocity.z:.12g}",
                "ax_mps2": f"{sample.acceleration.x:.12g}",
                "ay_mps2": f"{sample.acceleration.y:.12g}",
                "az_mps2": f"{sample.acceleration.z:.12g}",
            })


if __name__ == "__main__":
    raise SystemExit(main())
