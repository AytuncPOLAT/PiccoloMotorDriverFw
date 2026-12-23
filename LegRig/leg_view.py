"""3D rendering of the leg (matplotlib embedded in Tk)."""

import math

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from leg_kinematics import forward_kinematics, rot_x

BACKGROUND = "#1e2228"
PANE = (0.16, 0.18, 0.21, 1.0)
GRID = "#3a3f47"
THIGH_COLOR = "#f39c34"
SHANK_COLOR = "#3fa7f5"
MOTOR_COLORS = ("#8e9aaf", "#a3b1c6", "#7d8ba1")
MOTOR_CAP_COLOR = "#cfd6e2"
TARGET_OK = "#2ecc71"
TARGET_BAD = "#e74c3c"
GHOST_COLOR = "#e0e0e0"
PATH_COLOR = "#f1c40f"
MOTOR_GAP = 4.0


def _perpendicular_basis(axis):
    axis = axis / np.linalg.norm(axis)
    helper = np.array([0.0, 0.0, 1.0]) if abs(axis[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    a = np.cross(axis, helper)
    a /= np.linalg.norm(a)
    return axis, a, np.cross(axis, a)


def cylinder_meshes(center, axis, radius, height, segments=20):
    """Side surface and both end caps of a closed cylinder, as (X, Y, Z) grids."""
    axis, a, b = _perpendicular_basis(np.asarray(axis, dtype=float))
    center = np.asarray(center, dtype=float)
    theta = np.linspace(0.0, 2.0 * math.pi, segments)
    ring = np.outer(np.cos(theta), a) + np.outer(np.sin(theta), b)          # (segments, 3)
    meshes = []
    side = np.stack([center + axis * t + radius * ring for t in (-height / 2, height / 2)])
    meshes.append(("side", side))
    for t in (-height / 2, height / 2):
        cap = np.stack([center + axis * t + r * ring for r in (0.0, radius)])
        meshes.append(("cap", cap))
    return [(kind, m[..., 0], m[..., 1], m[..., 2]) for kind, m in meshes]


class LegView:
    def __init__(self, parent):
        self.figure = Figure(figsize=(7, 6), dpi=100, facecolor=BACKGROUND)
        self.figure.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.ax = self.figure.add_subplot(111, projection="3d", facecolor=BACKGROUND)
        self.canvas = FigureCanvasTkAgg(self.figure, master=parent)
        self.widget = self.canvas.get_tk_widget()
        self.widget.configure(background=BACKGROUND, highlightthickness=0)
        self._dynamic = []
        self._static = []
        self._static_key = None
        self._style_axes()
        self.ax.view_init(elev=18, azim=-128)

    def _style_axes(self):
        ax = self.ax
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.set_pane_color(PANE)
            axis._axinfo["grid"]["color"] = GRID
            axis.label.set_color("#aab2bf")
            axis.set_tick_params(colors="#7f8896", labelsize=7)
        ax.set_xlabel("x fwd [mm]", fontsize=8)
        ax.set_ylabel("y left [mm]", fontsize=8)
        ax.set_zlabel("z up [mm]", fontsize=8)

    def set_view(self, elev, azim):
        self.ax.view_init(elev=elev, azim=azim)
        self.canvas.draw_idle()

    # -- static scene (depends on geometry only) ---------------------------------

    def _ensure_static(self, cfg, show_ground, show_workspace, workspace_points):
        g, m = cfg.geometry, cfg.motor
        key = (g.thigh, g.shank, g.hip_offset, m.diameter, m.height, show_ground, show_workspace,
               id(workspace_points), tuple(cfg.home_foot))
        if key == self._static_key:
            return
        for artist in self._static:
            artist.remove()
        self._static = []
        self._static_key = key
        ax = self.ax

        reach = g.max_reach
        span = reach + 2.0 * m.height
        ax.set_xlim(-span * 0.7, span * 0.7)
        ax.set_ylim(-span * 0.7, span * 0.7)
        ax.set_zlim(-reach - 20.0, span * 0.5 - 20.0)
        ax.set_box_aspect((1.4 * span, 1.4 * span, reach + 0.5 * span), zoom=1.15)

        # Rig mounting plate above the hip actuators.
        radius = m.diameter / 2.0
        z0 = radius + 8.0
        xs = np.array([-2.6 * m.height - radius, radius + 30.0])
        ys = np.array([-2.0 * m.height - 3 * MOTOR_GAP - 20.0, radius + 20.0])
        px, py = np.meshgrid(xs, ys)
        self._static.append(ax.plot_surface(px, py, np.full_like(px, z0), color="#4a5260", alpha=0.55,
                                            linewidth=0, shade=False))
        self._static.append(ax.text(xs[0], ys[1], z0 + 6, "rig mount", color="#8f99a8", fontsize=7))

        if show_ground:
            gz = cfg.home_foot[2]
            g_span = reach * 0.9
            gx, gy = np.meshgrid(np.linspace(-g_span, g_span, 2), np.linspace(-g_span, g_span, 2))
            self._static.append(ax.plot_surface(gx, gy, np.full_like(gx, gz), color="#3c6e47", alpha=0.18,
                                                linewidth=0, shade=False))
        if show_workspace and workspace_points is not None and len(workspace_points):
            self._static.append(ax.scatter(workspace_points[:, 0], workspace_points[:, 1], workspace_points[:, 2],
                                           s=1.5, c="#5dade2", alpha=0.12, depthshade=False))

    # -- per-frame scene ---------------------------------------------------------

    def draw(self, cfg, q, target, reachable, measured_q=None, path=None,
             show_ground=True, show_workspace=False, workspace_points=None):
        self._ensure_static(cfg, show_ground, show_workspace, workspace_points)
        for artist in self._dynamic:
            artist.remove()
        self._dynamic = []
        ax = self.ax
        g, m = cfg.geometry, cfg.motor
        radius, height = m.diameter / 2.0, m.height
        pts = forward_kinematics(q, g)
        rx = rot_x(q[0])
        y_axis = rx @ np.array([0.0, 1.0, 0.0])

        # Actuators: abduction (fixed to the rig, axis x), hip flexion and knee (axis = abducted y).
        abd_center = np.array([-(radius + MOTOR_GAP + height / 2.0), 0.0, 0.0])
        hip_center = rx @ np.array([0.0, g.hip_offset - MOTOR_GAP - height / 2.0, 0.0])
        if cfg.knee_motor_at_hip:
            knee_center = rx @ np.array([0.0, g.hip_offset - 2 * MOTOR_GAP - 1.5 * height, 0.0])
        else:
            knee_center = pts["knee"] - y_axis * (MOTOR_GAP + height / 2.0)
        motors = ((abd_center, np.array([1.0, 0.0, 0.0])), (hip_center, y_axis), (knee_center, y_axis))
        for (center, axis), color in zip(motors, MOTOR_COLORS):
            for kind, x, y, z in cylinder_meshes(center, axis, radius, height):
                self._dynamic.append(ax.plot_surface(x, y, z, color=color if kind == "side" else MOTOR_CAP_COLOR,
                                                     linewidth=0, antialiased=False, shade=True, alpha=0.95))

        # Hip bracket from the abduction output to the hip, and the knee drive belt if remote.
        bracket = np.array([abd_center + np.array([height / 2.0, 0.0, 0.0]), pts["hip"], pts["hip_plane"]])
        self._dynamic += ax.plot(bracket[:, 0], bracket[:, 1], bracket[:, 2], color="#b0b8c4", linewidth=5,
                                 solid_capstyle="round")
        if cfg.knee_motor_at_hip:
            belt = np.array([pts["hip_plane"], pts["knee"]]) - y_axis * MOTOR_GAP * 3
            self._dynamic += ax.plot(belt[:, 0], belt[:, 1], belt[:, 2], color="#6c7a89", linewidth=2,
                                     linestyle="--")

        # Links.
        thigh = np.array([pts["hip_plane"], pts["knee"]])
        shank = np.array([pts["knee"], pts["foot"]])
        self._dynamic += ax.plot(thigh[:, 0], thigh[:, 1], thigh[:, 2], color=THIGH_COLOR, linewidth=9,
                                 solid_capstyle="round")
        self._dynamic += ax.plot(shank[:, 0], shank[:, 1], shank[:, 2], color=SHANK_COLOR, linewidth=7,
                                 solid_capstyle="round")
        joints = np.array([pts["hip_plane"], pts["knee"]])
        self._dynamic.append(ax.scatter(joints[:, 0], joints[:, 1], joints[:, 2], s=70, c="#ffffff",
                                        edgecolors="#222222", depthshade=False))
        foot = pts["foot"]
        self._dynamic.append(ax.scatter([foot[0]], [foot[1]], [foot[2]], s=160, c="#2b2b2b",
                                        edgecolors="#dddddd", depthshade=False))

        if measured_q is not None:
            mp = forward_kinematics(measured_q, g)
            ghost = np.array([mp["hip"], mp["hip_plane"], mp["knee"], mp["foot"]])
            self._dynamic += ax.plot(ghost[:, 0], ghost[:, 1], ghost[:, 2], color=GHOST_COLOR, linewidth=2,
                                     linestyle=":", marker="o", markersize=4)

        if path is not None and len(path) > 1:
            path = np.asarray(path)
            self._dynamic += ax.plot(path[:, 0], path[:, 1], path[:, 2], color=PATH_COLOR, linewidth=1.2,
                                     alpha=0.9)

        tcolor = TARGET_OK if reachable else TARGET_BAD
        self._dynamic.append(ax.scatter([target[0]], [target[1]], [target[2]], s=90, marker="x",
                                        c=tcolor, linewidths=2.5, depthshade=False))
        self._dynamic += ax.plot([target[0], target[0]], [target[1], target[1]],
                                 [target[2], ax.get_zlim()[0]], color=tcolor, linewidth=0.8, alpha=0.5)
        self.canvas.draw_idle()
