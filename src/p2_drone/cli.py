"""CLI local e integração de voo exclusivamente PX4 SITL autorizada."""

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
        prog="p2-drone", description="Planejamento, missão e integração PX4 SITL",
        epilog="Planejados, ainda não implementados: monitor, replay, run.",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    diagnostic = commands.add_parser("diagnose", help="diagnóstico passivo")
    diagnostic.add_argument("--backend", choices=("mock", "px4"), default="mock")
    diagnostic.add_argument("--output", help="salvar diagnóstico PX4 em JSON")
    validate = commands.add_parser("validate-config", help="validar configuração da Questão 1")
    validate.add_argument("--config", required=True, help="caminho do arquivo YAML")
    plan = commands.add_parser("plan", help="gerar referências matemáticas da Questão 1")
    plan.add_argument("--config", required=True, help="caminho do arquivo YAML")
    plan.add_argument("--frequency", type=float, help="frequência de amostragem em Hz; padrão do perfil")
    plan.add_argument("--output", help="exportar as amostras para CSV")
    simulate = commands.add_parser("simulate", help="simulação cinemática offline acelerada")
    simulate.add_argument("--config", required=True, help="perfil nominal da trajetória em YAML")
    simulate.add_argument("--sim-config", required=True, help="parâmetros do simulador em YAML")
    simulate.add_argument("--output", help="exportar amostras da simulação para CSV")
    mission = commands.add_parser("mission", help="executar a FSM Q1 em malha fechada cinemática")
    mission.add_argument("--backend", required=True, choices=("mock", "px4"), help="mock cinemático ou PX4 SITL autorizado")
    mission.add_argument("--config", required=True)
    mission.add_argument("--sim-config", help="obrigatório somente com --backend mock")
    mission.add_argument("--allow-sitl-flight", action="store_true")
    mission.add_argument("--mission-config", help="timeouts e cadência; padrão configs/mission.yaml equivalente embutido")
    mission.add_argument("--output", help="CSV observado, eventos e ground truth separado")
    mission.add_argument("--cancel-after", type=float, help="cancelar após N segundos lógicos")
    smoke = commands.add_parser("px4-smoke", help="decolar/pairar/pousar no SITL X500")
    smoke.add_argument("--allow-sitl-flight", action="store_true")
    smoke.add_argument("--altitude", type=float, default=1.0)
    smoke.add_argument("--output", default="logs/px4_smoke.csv")
    visualize = commands.add_parser("visualize", help="visualizar plano ou reproduzir resultados")
    source = visualize.add_mutually_exclusive_group(required=True)
    source.add_argument("--config", help="perfil da trajetória a simular")
    source.add_argument("--input", help="CSV exportado por plan ou simulate")
    visualize.add_argument("--sim-config", help="configuração do simulador (obrigatória com --config)")
    visualize.add_argument("--speed", type=float, choices=(0.5, 1.0, 2.0, 5.0, 10.0, 20.0), default=5.0,
                            help="velocidade inicial: 0.5, 1, 2, 5, 10 ou 20 (padrão 5)")
    visualize.add_argument("--save-figure", help="salvar PNG estático sem abrir janela")
    args = parser.parse_args(argv)
    if args.command == "px4-smoke" or (args.command in ("diagnose", "mission") and args.backend == "px4"):
        try:
            if args.command != "diagnose" and not args.allow_sitl_flight:
                raise ValueError("PX4 exige --allow-sitl-flight; somente SITL X500 verificado")
            from p2_drone.adapters.px4.runner import run_cli
            return run_cli(args)
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            print(f"PX4 indisponível/falha: {exc}", file=sys.stderr)
            return 2
    if args.command == "diagnose":
        return diagnose()
    if args.command == "visualize":
        return _visualize(args)
    if args.command == "mission":
        return _mission(args)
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
    if args.command == "simulate":
        from p2_drone.simulation import (
            SimulationConfigError, load_simulation_config, run_simulation,
        )
        from p2_drone.trajectory import generate_square_trajectory

        try:
            sim_config = load_simulation_config(args.sim_config)
            trajectory = generate_square_trajectory(config)
            run = run_simulation(
                trajectory, sim_config, profile_id=config.profile,
                profile_type=config.profile_type,
            )
            if args.output:
                _write_simulation_csv(args.output, run)
        except (OSError, ValueError, SimulationConfigError) as exc:
            print(f"Falha na simulação: {exc}", file=sys.stderr)
            return 2
        _print_simulation(run)
        if args.output:
            print(f"CSV exportado: {args.output} ({len(run.samples)} amostras)")
        print("Simulação cinemática; não comprova permanência contínua nem voo físico")
        return 0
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


def _mission(args) -> int:
    try:
        if not args.sim_config:
            raise ValueError("--sim-config é obrigatório com --backend mock")
        from p2_drone.core.config import load_square_config
        from p2_drone.simulation import load_simulation_config
        from p2_drone.mission.config import MissionConfig, load_mission_config
        from p2_drone.mission.runner import run_kinematic_mission, write_mission_csv
        config = load_mission_config(args.mission_config) if args.mission_config else MissionConfig()
        run = run_kinematic_mission(load_square_config(args.config),
            load_simulation_config(args.sim_config), config, cancel_after_s=args.cancel_after)
        if args.output:
            write_mission_csv(args.output, run)
    except (OSError, ValueError, ImportError) as exc:
        print(f"Falha na missão: {exc}", file=sys.stderr)
        return 2
    print(f"Resultado da missão: {run.result} (evidência exclusivamente cinemática)")
    print(f"Perfil: {run.profile_id} ({run.profile_type})")
    print(f"Duração lógica: {run.duration_s:.6f} s; processamento: {run.computation_time_s:.6f} s")
    print(f"Vértices visitados: {' → '.join(run.visited)}")
    for vertex, duration in run.hovers:
        print(f"Permanência contínua válida em {vertex}: {duration:.6f} s")
    print(f"Reinícios de permanência: {run.hover_resets}")
    xy_error = ('indisponível' if run.maximum_hover_horizontal_error_m is None
                else f'{run.maximum_hover_horizontal_error_m:.9f} m')
    z_error = ('indisponível' if run.maximum_hover_vertical_error_m is None
               else f'{run.maximum_hover_vertical_error_m:.9f} m')
    print(f"Erros máximos durante HOVER: XY={xy_error}; Z={z_error}")
    print(f"Retorno confirmado: {run.return_confirmed}; pouso confirmado: {run.landing_confirmed}")
    precontact = run.precontact_vertical_velocity_mps
    print(f"Velocidade vertical pré-contato: {precontact if precontact is not None else 'indisponível'} m/s")
    print(f"Falhas/interrupções: {', '.join(run.failures) or 'nenhuma'}")
    if args.output:
        print(f"CSV: {args.output}; eventos: {args.output}.events.csv; avaliação: {args.output}.truth.csv; resumo: {args.output}.summary.json")
    print("Tolerâncias: propostas de engenharia, sem aprovação docente; não comprova Gazebo ou voo real")
    return 0 if run.result == 'COMPLETED' else 130 if run.result == 'ABORTED' else 1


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


def _print_simulation(run) -> None:
    metrics = run.metrics
    print(f"Perfil: {run.profile_id} ({run.profile_type})")
    print(f"Duração simulada: {run.simulated_duration_s:.6f} s")
    print(f"Tempo computacional: {run.computation_time_s:.6f} s")
    print(f"Amostras: {len(run.samples)}")
    print(f"Métricas de posição: {metrics.source}")
    print(f"RMSE 3D de posição: {metrics.position_rmse_m:.9f} m")
    print(f"Erro horizontal máximo: {metrics.maximum_horizontal_error_m:.9f} m")
    print(f"Erro vertical máximo: {metrics.maximum_vertical_error_m:.9f} m")
    print(f"Velocidade horizontal máxima: {metrics.maximum_horizontal_speed_mps:.9f} m/s")
    print(f"Velocidade vertical máxima: {metrics.maximum_vertical_speed_mps:.9f} m/s")
    print(f"Aceleração máxima: {metrics.maximum_acceleration_mps2:.9f} m/s²")
    print(f"Erro final de posição: {metrics.final_position_error_m:.9f} m")
    print(f"Seed: {run.seed}; perturbações: {'ativas' if run.perturbations_enabled else 'desativadas'}")


def _write_simulation_csv(path: str, run) -> None:
    fields = (
        "profile_id", "profile_type", "timestamp_s", "segment_id", "segment_kind",
        "nominal_dwell", "reference_x_m", "reference_y_m", "reference_z_m",
        "true_x_m", "true_y_m", "true_z_m", "observed_x_m", "observed_y_m",
        "observed_z_m", "reference_vx_mps", "reference_vy_mps", "reference_vz_mps",
        "true_vx_mps", "true_vy_mps", "true_vz_mps", "true_ax_mps2",
        "true_ay_mps2", "true_az_mps2", "horizontal_error_m", "vertical_error_m",
        "position_error_m", "ground_contact", "seed", "perturbations_enabled",
    )
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for frame in run.samples:
            ref, truth = frame.reference, frame.true_state
            observed = frame.observed.position.value
            writer.writerow({
                "profile_id": run.profile_id, "profile_type": run.profile_type,
                "timestamp_s": f"{frame.simulation_time_s:.12g}",
                "segment_id": ref.segment_id, "segment_kind": ref.kind.value,
                "nominal_dwell": str(ref.nominal_dwell).lower(),
                **{f"reference_{axis}_m": f"{getattr(ref.position, axis):.12g}" for axis in "xyz"},
                **{f"true_{axis}_m": f"{getattr(truth.position, axis):.12g}" for axis in "xyz"},
                **{f"observed_{axis}_m": f"{getattr(observed, axis):.12g}" for axis in "xyz"},
                **{f"reference_v{axis}_mps": f"{getattr(ref.velocity, axis):.12g}" for axis in "xyz"},
                **{f"true_v{axis}_mps": f"{getattr(truth.velocity, axis):.12g}" for axis in "xyz"},
                **{f"true_a{axis}_mps2": f"{getattr(truth.acceleration, axis):.12g}" for axis in "xyz"},
                "horizontal_error_m": f"{frame.horizontal_error_m:.12g}",
                "vertical_error_m": f"{frame.vertical_error_m:.12g}",
                "position_error_m": f"{frame.position_error_m:.12g}",
                "ground_contact": frame.ground_contact.value,
                "seed": run.seed, "perturbations_enabled": str(run.perturbations_enabled).lower(),
            })


def _visualize(args) -> int:
    from p2_drone.visualization import (
        PlaybackController, VisualizationError, data_from_run, load_csv,
        save_figure, show_player,
    )

    try:
        if args.input:
            if args.sim_config:
                raise VisualizationError("--sim-config não deve ser usado junto com --input")
            data = load_csv(args.input)
        else:
            if not args.sim_config:
                raise VisualizationError("--sim-config é obrigatório quando --config é usado")
            from p2_drone.core.config import load_square_config
            from p2_drone.simulation import load_simulation_config, run_simulation
            from p2_drone.trajectory import generate_square_trajectory

            profile = load_square_config(args.config)
            sim_config = load_simulation_config(args.sim_config)
            run = run_simulation(
                generate_square_trajectory(profile), sim_config,
                profile_id=profile.profile, profile_type=profile.profile_type,
            )
            data = data_from_run(run)
        controller = PlaybackController(data, speed=args.speed)
        print(f"Perfil: {data.profile_id} ({data.profile_type}); duração lógica: {data.duration_s:g} s")
        if args.save_figure:
            save_figure(data, args.save_figure)
            print(f"Figura salva: {args.save_figure}")
            return 0
        show_player(data, controller)
        return 0
    except (OSError, ValueError) as exc:
        print(f"Falha na visualização: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
