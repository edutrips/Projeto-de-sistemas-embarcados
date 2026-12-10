"""Renderização Matplotlib opcional; nenhum import gráfico ocorre ao importar o módulo."""

from math import isfinite
from pathlib import Path
from time import perf_counter

from p2_drone.visualization.playback import (
    PLAYBACK_SPEEDS,
    PlaybackController,
    PlaybackData,
    PlaybackSample,
    VisualizationError,
)


def _matplotlib(*, headless: bool):
    try:
        import matplotlib
        if headless:
            matplotlib.use("Agg", force=True)
        # A venv using --system-site-packages can encounter the OS namespace
        # package before Matplotlib's newer mpl_toolkits modules.
        import mpl_toolkits
        local_toolkits = Path(matplotlib.__file__).resolve().parent.parent / "mpl_toolkits"
        if local_toolkits.is_dir() and str(local_toolkits) not in mpl_toolkits.__path__:
            mpl_toolkits.__path__.insert(0, str(local_toolkits))
        from mpl_toolkits.mplot3d import Axes3D
        from matplotlib.projections import register_projection
        register_projection(Axes3D)
        import matplotlib.pyplot as plt
    except Exception as exc:
        raise VisualizationError(
            "Matplotlib não está funcional neste ambiente. Instale a dependência "
            "opcional com `.venv/bin/python -m pip install -e '.[visualization]'`. "
            f"Detalhe: {exc}"
        ) from exc
    return matplotlib, plt


def _valid_points(samples: tuple[PlaybackSample, ...], field: str):
    points = [getattr(sample, field) for sample in samples]
    return [point for point in points if all(value is not None for value in point)]


def _component(sample: PlaybackSample, field: str, axis: int):
    value = getattr(sample, field)[axis]
    return float("nan") if value is None else value


def _set_spatial_marker(line, position):
    if position is None or any(value is None for value in position):
        line.set_data([], [])
        line.set_3d_properties([])
    else:
        line.set_data([position[0]], [position[1]])
        line.set_3d_properties([position[2]])


def _position_at(sample: PlaybackSample):
    if all(value is not None for value in sample.true_position_m):
        return sample.true_position_m
    if all(value is not None for value in sample.reference_position_m):
        return sample.reference_position_m
    return None


def create_figure(data: PlaybackData, *, headless: bool = False):
    """Cria a figura sem tocar nos dados; o caller decide mostrar ou salvar."""
    _, plt = _matplotlib(headless=headless)
    figure = plt.figure(figsize=(15, 10))
    grid = figure.add_gridspec(3, 2, height_ratios=(1.05, 0.9, 1.0))
    ax3d = figure.add_subplot(grid[0, 0], projection="3d")
    axxy = figure.add_subplot(grid[0, 1])
    axposition = figure.add_subplot(grid[1, :])
    axvelocity = figure.add_subplot(grid[2, 0])
    axerror = figure.add_subplot(grid[2, 1])
    axes = (axposition, axvelocity, axerror)
    times = [sample.timestamp_s for sample in data.samples]

    style = {
        "reference_position_m": ("tab:blue", "Referência nominal", "--"),
        "true_position_m": ("tab:green", "Estado verdadeiro simulado", "-"),
        "observed_position_m": ("tab:orange", "Posição observada", ":"),
    }
    for field, (color, label, linestyle) in style.items():
        points = _valid_points(data.samples, field)
        if points:
            ax3d.plot(*zip(*points), color=color, linestyle=linestyle, label=label, linewidth=1.6)
            axxy.plot([point[0] for point in points], [point[1] for point in points],
                      color=color, linestyle=linestyle, label=label, linewidth=1.6)

    coords = [p for field in style for p in _valid_points(data.samples, field)]
    if coords:
        xvalues = [point[0] for point in coords]
        yvalues = [point[1] for point in coords]
        zvalues = [point[2] for point in coords]
        extent = max(max(xvalues) - min(xvalues), max(yvalues) - min(yvalues),
                     max(zvalues) - min(zvalues), 1.0)
        pad = extent * 0.08
        xlim = (min(xvalues) - pad, max(xvalues) + pad)
        ylim = (min(yvalues) - pad, max(yvalues) + pad)
        zmin, zmax = min(0.0, min(zvalues)), max(zvalues) + pad
        ax3d.set_xlim(*xlim)
        ax3d.set_ylim(*ylim)
        ax3d.set_zlim(zmin, zmax if zmax > zmin else zmin + 1)
        ax3d.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0],
                             max(zmax - zmin, extent * .1)))
        axxy.set_xlim(*xlim)
        axxy.set_ylim(*ylim)
        try:
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            plane = Poly3DCollection(
                [[(xlim[0], ylim[0], 0), (xlim[1], ylim[0], 0),
                  (xlim[1], ylim[1], 0), (xlim[0], ylim[1], 0)]],
                facecolor="gray", alpha=0.12, edgecolor="gray",
            )
            ax3d.add_collection3d(plane)
            ax3d.text((xlim[0] + xlim[1]) / 2, (ylim[0] + ylim[1]) / 2,
                      0, "Plano do solo (z=0)", fontsize=8, ha="center")
        except (ImportError, AttributeError):
            ax3d.plot([xlim[0], xlim[1], xlim[1], xlim[0], xlim[0]],
                      [ylim[0], ylim[0], ylim[1], ylim[1], ylim[0]],
                      [0, 0, 0, 0, 0], color="gray", alpha=0.5)
        for vertex in "ABCD":
            matching = next((sample for sample in data.samples
                             if sample.segment_id == f"hover_{vertex}"
                             and all(v is not None for v in sample.reference_position_m)), None)
            if matching:
                x, y, z = matching.reference_position_m
                ax3d.text(x, y, z, f" {vertex}", color="black", weight="bold")
                axxy.annotate(vertex, (x, y), xytext=(4, 4), textcoords="offset points", weight="bold")
    else:
        ax3d.text2D(.1, .5, "Posição 3D indisponível no registro", transform=ax3d.transAxes)
        axxy.text(.1, .5, "Posição XY indisponível", transform=axxy.transAxes)

    ax3d.set(title="Trajetória 3D", xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
    axxy.set(title="Vista superior XY", xlabel="X (m)", ylabel="Y (m)", aspect="equal")
    position_fields = ("reference_position_m", "true_position_m", "observed_position_m")
    pos_labels = ("X (m)", "Y (m)", "Z (m)")
    colors = {"reference_position_m": "tab:blue", "true_position_m": "tab:green",
              "observed_position_m": "tab:orange"}
    for field in position_fields:
        for component in range(3):
            values = [_component(sample, field, component) for sample in data.samples]
            if any(isfinite(value) for value in values):
                axposition.plot(times, values, color=colors[field],
                                linestyle=("--" if field == "reference_position_m" else
                                           ":" if field == "observed_position_m" else "-"),
                                alpha=(1 if component == 0 else .72),
                                label=f"{field.removesuffix('_position_m')} {pos_labels[component][0]}")
    axposition.set(title="Posição ao longo do tempo", ylabel="Posição (m)")
    if axposition.lines:
        axposition.legend(fontsize=7, ncol=3)

    velocity_styles = (("reference_velocity_mps", "tab:blue", "Referência"),
                       ("true_velocity_mps", "tab:green", "Simulada verdadeira"))
    for field, color, prefix in velocity_styles:
        for component, axis_label in enumerate("xyz"):
            values = [_component(sample, field, component) for sample in data.samples]
            if any(isfinite(value) for value in values):
                axvelocity.plot(times, values, color=color, alpha=1 - .13 * component,
                                linestyle="--" if field.startswith("reference") else "-",
                                label=f"{prefix} {axis_label.upper()}")
    axvelocity.set(title="Velocidade", xlabel="Tempo lógico (s)", ylabel="Velocidade (m/s)")
    if axvelocity.lines:
        axvelocity.legend(fontsize=7, ncol=2)
    else:
        axvelocity.text(.1, .5, "Velocidade indisponível", transform=axvelocity.transAxes)

    error_series = (("horizontal_error_m", "Erro horizontal", "tab:purple"),
                    ("vertical_error_m", "Erro vertical", "tab:brown"),
                    ("position_error_m", "Erro 3D", "tab:red"))
    for field, label, color in error_series:
        values = [float("nan") if getattr(sample, field) is None else getattr(sample, field)
                  for sample in data.samples]
        if any(isfinite(value) for value in values):
            axerror.plot(times, values, color=color, label=label)
    axerror.set(title="Erros de rastreamento (ground truth)", xlabel="Tempo lógico (s)", ylabel="Erro (m)")
    if axerror.lines:
        axerror.legend(fontsize=8)
    else:
        axerror.text(.08, .5, "Métricas de erro indisponíveis no CSV", transform=axerror.transAxes)

    marker3d, = ax3d.plot([], [], [], marker="o", color="black", markersize=8,
                           linestyle="None", label="Posição atual")
    markerxy, = axxy.plot([], [], marker="o", color="black", markersize=8,
                          linestyle="None", label="Posição atual")
    observed3d, = ax3d.plot([], [], [], marker="x", color="tab:orange", markersize=8,
                             linestyle="None", label="Observação atual")
    observedxy, = axxy.plot([], [], marker="x", color="tab:orange", markersize=8,
                             linestyle="None", label="Observação atual")
    cursor_lines = [axis.axvline(0, color="black", alpha=.65, linewidth=1) for axis in axes]
    current_dots = []
    for axis in axes:
        dot, = axis.plot([], [], marker="o", color="black", linestyle="None", markersize=5)
        current_dots.append(dot)
    status = figure.text(.01, .88, "", va="top", fontsize=9)
    handles, labels = ax3d.get_legend_handles_labels()
    if handles:
        figure.legend(handles, labels, loc="upper center", ncol=5,
                      bbox_to_anchor=(.58, .88), fontsize=8, framealpha=.9)
    metrics = getattr(data, "summary_metrics", ())
    metrics_text = ("Métricas ground truth: " + "\n".join(metrics)
                    if metrics else "Métricas agregadas: indisponíveis neste CSV")
    figure.suptitle(
        f"Perfil {data.profile_id} ({data.profile_type}) — duração lógica {data.duration_s:g} s",
        fontsize=11, y=.99,
    )
    figure.text(.5, .95, metrics_text, ha="center", va="top", fontsize=8)
    figure.subplots_adjust(top=.82, hspace=.43, wspace=.28, bottom=.10 if headless else .23)
    artists = {
        "marker3d": marker3d, "markerxy": markerxy,
        "observed3d": observed3d, "observedxy": observedxy,
        "cursor_lines": cursor_lines, "current_dots": current_dots,
        "status": status, "axes": axes,
    }
    return figure, artists


def update_figure(data: PlaybackData, controller: PlaybackController, artists) -> None:
    """Atualiza somente marcadores e cursores; linhas completas não são recalculadas."""
    sample = controller.sample_at()
    position = _position_at(sample)
    _set_spatial_marker(artists["marker3d"], position)
    artists["markerxy"].set_data(
        [] if position is None else [position[0]],
        [] if position is None else [position[1]],
    )
    observed = sample.observed_position_m
    _set_spatial_marker(artists["observed3d"], observed)
    artists["observedxy"].set_data(
        [] if any(v is None for v in observed) else [observed[0]],
        [] if any(v is None for v in observed) else [observed[1]],
    )
    for axis, line, dot in zip(artists["axes"], artists["cursor_lines"], artists["current_dots"]):
        line.set_xdata([controller.time_s, controller.time_s])
        value = None
        if axis.get_title() == "Posição ao longo do tempo":
            value = sample.true_position_m[2]  # marcador Z no gráfico multissérie
        elif axis.get_title() == "Velocidade":
            value = sample.true_velocity_mps[2]
        elif axis.get_title().startswith("Erros"):
            value = sample.position_error_m
        if value is None:
            dot.set_data([], [])
        else:
            dot.set_data([controller.time_s], [value])
    artists["status"].set_text(
        f"t = {controller.time_s:.2f} / {data.duration_s:.2f} s | "
        f"segmento: {sample.segment_id or 'indisponível'} | {controller.speed:g}x"
    )


def save_figure(data: PlaybackData, path: str) -> None:
    _, plt = _matplotlib(headless=True)
    figure, artists = create_figure(data, headless=True)
    controller = PlaybackController(data)
    update_figure(data, controller, artists)
    try:
        figure.savefig(path, dpi=140, bbox_inches="tight")
    except OSError as exc:
        raise VisualizationError(f"não foi possível salvar a figura em {path}: {exc}") from exc
    finally:
        plt.close(figure)


def show_player(data: PlaybackData, controller: PlaybackController) -> None:
    matplotlib, plt = _matplotlib(headless=False)
    backend = str(matplotlib.get_backend()).lower()
    if "agg" in backend or "pdf" in backend or "svg" in backend or "ps" == backend:
        raise VisualizationError(
            f"backend Matplotlib '{matplotlib.get_backend()}' não oferece janela gráfica; "
            "use --save-figure caminho.png"
        )
    figure, artists = create_figure(data)
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Button, RadioButtons, Slider

    button_ax = figure.add_axes([.03, .08, .12, .055])
    reset_ax = figure.add_axes([.17, .08, .12, .055])
    slider_ax = figure.add_axes([.34, .095, .40, .03])
    speed_ax = figure.add_axes([.79, .035, .17, .20])
    play_button = Button(button_ax, "Iniciar")
    reset_button = Button(reset_ax, "Reiniciar")
    slider = Slider(slider_ax, "Tempo (s)", 0, data.duration_s or 1,
                    valinit=controller.time_s, valstep=None)
    speed_buttons = RadioButtons(speed_ax, [f"{speed:g}x" for speed in PLAYBACK_SPEEDS],
                                 active=PLAYBACK_SPEEDS.index(controller.speed))
    previous_wall_time = [perf_counter()]
    updating_slider = [False]

    def on_play(_event):
        if controller.playing:
            controller.pause()
            play_button.label.set_text("Iniciar")
        else:
            controller.play()
            play_button.label.set_text("Pausar")
        figure.canvas.draw_idle()

    def on_reset(_event):
        controller.reset()
        slider.set_val(0)
        play_button.label.set_text("Iniciar")
        update_figure(data, controller, artists)
        figure.canvas.draw_idle()

    def on_seek(value):
        if not updating_slider[0]:
            controller.seek(value)
            update_figure(data, controller, artists)
            figure.canvas.draw_idle()

    def on_speed(label):
        controller.set_speed(float(label.removesuffix("x")))
        update_figure(data, controller, artists)
        figure.canvas.draw_idle()

    def on_frame(_frame):
        now = perf_counter()
        elapsed = max(0, now - previous_wall_time[0])
        previous_wall_time[0] = now
        controller.advance(elapsed)
        updating_slider[0] = True
        slider.set_val(controller.time_s)
        updating_slider[0] = False
        update_figure(data, controller, artists)
        if not controller.playing:
            play_button.label.set_text("Iniciar")
        return ()

    play_button.on_clicked(on_play)
    reset_button.on_clicked(on_reset)
    slider.on_changed(on_seek)
    speed_buttons.on_clicked(on_speed)
    animation = FuncAnimation(figure, on_frame, interval=33, blit=False,
                              cache_frame_data=False)
    # Keep animation referenced until show() returns.
    figure._p2_animation = animation
    update_figure(data, controller, artists)
    plt.show()
