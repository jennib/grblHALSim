"""Interactive machine-coordinate view of the virtual router."""

from itertools import product
from math import cos, isfinite, pi, sin
import tkinter as tk


BACKGROUND = "#111923"
TRANSPARENT = "#ff00ff"
FLOAT_WIDTH, FLOAT_HEIGHT = 280, 200
TOOL = "#57def0"
PLATE = "#d89847"
CONTACT = "#ffdd83"
ORIGIN = "#9cd787"
COLLISION = "#ff5969"


def dot(first, second):
    return sum(a * b for a, b in zip(first, second))


def face_normal(points):
    origin, first, second = points[:3]
    ux, uy, uz = (a - b for a, b in zip(first, origin))
    vx, vy, vz = (a - b for a, b in zip(second, origin))
    normal = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
    length = dot(normal, normal) ** 0.5
    return tuple(value / length for value in normal) if length else None


def clip_face(points, edges, distances, side):
    """Clip a polygon while keeping track of its original edges."""
    clipped, original_edges = [], []
    for index, (point, distance) in enumerate(zip(points, distances)):
        previous, previous_distance = points[index - 1], distances[index - 1]
        inside = side * distance >= 0
        if inside != (side * previous_distance >= 0):
            fraction = previous_distance / (previous_distance - distance)
            clipped.append(tuple(a + (b - a) * fraction for a, b in zip(previous, point)))
            original_edges.append(not inside and edges[index])
        if inside:
            clipped.append(point)
            original_edges.append(edges[index])
    return clipped, original_edges


def paint_order(faces, toward_camera):
    """Walk the face planes back to front for this orthographic camera."""
    if not faces:
        return
    points, _, normal, _ = faces[0]
    offset = dot(normal, points[0])
    sides = ([], [])
    coplanar = [faces[0]]
    for face in faces[1:]:
        polygon, color, plane, edges = face
        distances = [dot(normal, point) - offset for point in polygon]
        distances = [0.0 if abs(distance) < 1e-7 else distance for distance in distances]
        low, high = min(distances), max(distances)
        if low == high == 0:
            coplanar.append(face)
        elif high <= 0 or low >= 0:
            sides[int(low >= 0)].append(face)
        else:
            for side in (-1, 1):
                clipped, kept_edges = clip_face(polygon, edges or (True,) * len(polygon), distances, side)
                sides[int(side > 0)].append((clipped, color, plane, kept_edges))
    near = int(dot(normal, toward_camera) >= 0)
    yield from paint_order(sides[1 - near], toward_camera)
    yield from coplanar
    yield from paint_order(sides[near], toward_camera)


class MachineView(tk.Toplevel):
    def __init__(self, root, *, on_close=None):
        super().__init__(root, bg=BACKGROUND)
        self.on_close = on_close
        self.title("Simulator · 3D View")
        self.window_system = self.tk.call("tk", "windowingsystem")
        self.geometry("640x480")
        self.minsize(220, 150)
        self.scene = None
        self.bar = tk.Frame(self, bg=BACKGROUND)
        bar = self.bar
        bar.pack(fill="x", padx=6, pady=(4, 0))
        tk.Button(bar, text="Reset", command=self.reset_camera).pack(side="right")
        self.always_on_top = tk.BooleanVar(master=self, value=True)
        self.topmost_control = tk.Checkbutton(
            bar, text="On top", variable=self.always_on_top, command=self.update_topmost,
            bg=BACKGROUND, fg="#c2cdd7", activebackground=BACKGROUND, activeforeground="#ffffff",
            selectcolor=BACKGROUND,
        )
        self.topmost_control.pack(side="right", padx=4)
        self.floating = tk.BooleanVar(master=self, value=False)
        self.update_topmost()
        self.legend_timer = None
        if self.window_system in ("win32", "aqua"):
            tk.Checkbutton(
                bar, text="Float", variable=self.floating, command=self.update_floating,
                bg=BACKGROUND, fg="#c2cdd7", activebackground=BACKGROUND, activeforeground="#ffffff",
                selectcolor=BACKGROUND,
            ).pack(side="left")
        if self.window_system == "win32":
            self.bind("<Map>", self.open_floating)
        self.canvas = tk.Canvas(self, bg=BACKGROUND, highlightthickness=0, width=1, height=1)
        self.canvas.pack(fill="both", expand=True)
        self.details = tk.Frame(self, bg=BACKGROUND)
        self.details.pack(fill="x")
        self.legend = tk.Frame(self.details, bg=BACKGROUND)
        legend = self.legend
        legend.pack(fill="x", padx=8)
        self.legend_labels = []
        for full, short, color in (("Tool tip", "Tool", TOOL), ("Touch plate", "Plate", PLATE),
                                   ("Probe contacts", "Probe", CONTACT), ("Work zero", "W0", ORIGIN)):
            label = tk.Label(legend, text=full, bg=BACKGROUND, fg=color)
            label.pack(side="left", padx=(0, 12))
            label.bind("<ButtonRelease-3>", self.popup_float_menu)
            if self.window_system == "aqua":
                label.bind("<ButtonRelease-2>", self.popup_float_menu)
                label.bind("<Control-ButtonRelease-1>", self.popup_float_menu)
            self.legend_labels.append((label, full, short))
        for widget in (self.canvas, *(label for label, _, _ in self.legend_labels)):
            widget.bind("<Enter>", self.schedule_legend)
            widget.bind("<Leave>", self.schedule_legend_hide)
        self.compact = False
        self.coordinates = tk.Label(self.details, bg=BACKGROUND, fg="#c2cdd7", anchor="w", padx=8)
        self.coordinates.pack(fill="x", pady=(0, 4))
        self.bind("<Configure>", self.resize_details)
        self.canvas.bind("<Configure>", lambda _event: self.draw())
        self.canvas.bind("<ButtonPress-3>", self.begin_context_click)
        self.canvas.bind("<ButtonRelease-3>", self.show_float_menu)
        self.canvas.bind("<B3-Motion>", self.drag_float_preview)
        self.canvas.bind("<Shift-ButtonPress-1>", self.begin_window_drag)
        self.canvas.bind("<Shift-B1-Motion>", self.move_float_window)
        self.canvas.bind("<Shift-ButtonPress-3>", self.begin_window_drag)
        self.canvas.bind("<Shift-B3-Motion>", self.resize_float_window)
        self.canvas.bind("<Shift-ButtonRelease-3>", lambda _event: "break" if self.floating.get() else None)
        if self.window_system == "aqua":
            self.canvas.bind("<ButtonPress-2>", self.begin_context_click)
            self.canvas.bind("<ButtonRelease-2>", self.show_float_menu)
            self.canvas.bind("<B2-Motion>", self.drag_float_preview)
            self.canvas.bind("<Shift-ButtonPress-2>", self.begin_window_drag)
            self.canvas.bind("<Shift-B2-Motion>", self.resize_float_window)
            self.canvas.bind("<Shift-ButtonRelease-2>", lambda _event: "break" if self.floating.get() else None)
            self.canvas.bind("<Control-ButtonRelease-1>", self.popup_float_menu)
        self.bind("<Escape>", lambda _event: self.exit_float())
        self.float_menu = tk.Menu(self, tearoff=False)
        self.float_menu.add_command(label="Exit Float", command=self.exit_float)
        self.float_menu.add_command(label="Reset view", command=self.reset_camera)
        self.float_menu.add_command(label="Close 3D view", command=self.destroy)
        self.canvas.bind("<MouseWheel>", lambda event: self.zoom_camera(1 if event.delta > 0 else -1))
        self.canvas.bind("<Button-4>", lambda _event: self.zoom_camera(1))
        self.canvas.bind("<Button-5>", lambda _event: self.zoom_camera(-1))
        self.reset_camera()

    def open_floating(self, event):
        if event.widget is self:
            self.unbind("<Map>")
            self.floating.set(True)
            self.update_floating()

    def resize_details(self, event):
        if event.widget is not self:
            return
        compact = event.width < 460 or event.height < 320
        if compact == self.compact:
            return
        self.compact = compact
        for label, full, short in self.legend_labels:
            label.configure(text=short if compact else full)
            label.pack_configure(padx=(0, 4 if compact else 12))
        self.update_coordinate_visibility()

    def update_coordinate_visibility(self):
        if self.compact or self.floating.get():
            self.coordinates.pack_forget()
        else:
            self.coordinates.pack(fill="x", pady=(0, 4))

    def update_topmost(self):
        self.attributes("-topmost", self.floating.get() or self.always_on_top.get())

    def update_floating(self):
        floating = self.floating.get()
        self.cancel_legend_timer()
        if self.window_system == "win32":
            self.withdraw()
            self.overrideredirect(floating)
            self.attributes("-transparentcolor", TRANSPARENT if floating else "")
            background = TRANSPARENT if floating else BACKGROUND
        else:
            self.attributes("-transparent", floating)
            background = "systemTransparent" if floating else BACKGROUND
        for widget in (self, self.canvas, self.details, self.legend):
            widget.configure(bg=background)
        for label, _, _ in self.legend_labels:
            label.configure(bg=background)
        if floating:
            width, height = self.winfo_width(), self.winfo_height()
            self.windowed_size = f"{width}x{height}"
            self.windowed_zoom = self.zoom
            self.zoom = 1.0
            self.geometry(f"{min(width, FLOAT_WIDTH)}x{min(height, FLOAT_HEIGHT)}")
            self.bar.pack_forget()
            self.details.pack_forget()
        else:
            self.details.place_forget()
            self.details.pack(fill="x")
            self.geometry(self.windowed_size)
            self.zoom = self.windowed_zoom
            self.bar.pack(fill="x", padx=6, pady=(4, 0), before=self.canvas)
        self.update_coordinate_visibility()
        if self.window_system == "win32":
            self.deiconify()
        self.update_topmost()
        self.draw()

    def cancel_legend_timer(self):
        if self.legend_timer is not None:
            self.after_cancel(self.legend_timer)
            self.legend_timer = None

    def schedule_legend(self, _event):
        if self.floating.get():
            self.cancel_legend_timer()
            if not self.details.winfo_manager():
                self.legend_timer = self.after(2000, self.show_float_legend)

    def schedule_legend_hide(self, _event):
        if self.floating.get():
            self.cancel_legend_timer()
            if self.details.winfo_manager():
                self.legend_timer = self.after(400, self.hide_float_legend)

    def show_float_legend(self):
        self.legend_timer = None
        self.details.place(relx=0, rely=1, relwidth=1, anchor="sw")
        self.details.lift()

    def hide_float_legend(self):
        self.legend_timer = None
        self.details.place_forget()

    def destroy(self):
        self.cancel_legend_timer()
        if self.on_close is not None:
            self.on_close(self)
        super().destroy()

    def exit_float(self):
        if self.floating.get():
            self.floating.set(False)
            self.update_floating()

    def begin_context_click(self, event):
        self.context_start = event.x_root, event.y_root
        self.context_dragged = False
        self.begin_window_drag(event)

    def drag_float_preview(self, event):
        if self.floating.get() and hasattr(self, "context_start"):
            x, y = self.context_start
            if self.context_dragged or abs(event.x_root - x) + abs(event.y_root - y) > 3:
                self.context_dragged = True
                self.move_float_window(event)

    def show_float_menu(self, event):
        if self.floating.get() and hasattr(self, "context_start"):
            x, y = self.context_start
            if not self.context_dragged and abs(event.x_root - x) + abs(event.y_root - y) <= 3:
                self.popup_float_menu(event)

    def popup_float_menu(self, event):
        if self.floating.get():
            try:
                self.float_menu.tk_popup(event.x_root, event.y_root)
            finally:
                self.float_menu.grab_release()

    def begin_window_drag(self, event):
        if self.floating.get():
            self.window_drag = (event.x_root, event.y_root, self.winfo_x(), self.winfo_y(),
                                self.winfo_width(), self.winfo_height())
            return "break"

    def move_float_window(self, event):
        if self.floating.get() and hasattr(self, "window_drag"):
            mx, my, x, y, _, _ = self.window_drag
            self.geometry(f"+{x + event.x_root - mx}+{y + event.y_root - my}")
            return "break"

    def resize_float_window(self, event):
        if self.floating.get() and hasattr(self, "window_drag"):
            mx, my, _, _, width, height = self.window_drag
            min_width, min_height = self.minsize()
            width = max(min_width, width + event.x_root - mx)
            height = max(min_height, height + event.y_root - my)
            self.geometry(f"{width}x{height}")
            return "break"

    def reset_camera(self):
        self.azimuth, self.elevation = 0.55, 0.62
        self.zoom = 1.0
        self.draw()

    def zoom_camera(self, direction):
        if not self.floating.get():
            self.zoom = min(24, max(0.4, self.zoom * 1.15 ** direction))
            self.draw()

    def update_scene(self, engine, board_setting):
        scene = None
        if engine is not None:
            bounds = engine.bounds()
            try:
                board_z = float(board_setting)
            except ValueError:
                board_z = bounds[2][0]
            if not isfinite(board_z):
                board_z = bounds[2][0]
            scene = (bounds, board_z, engine.position, engine.plate,
                     engine.work_offset(engine.modal.workspace), tuple(engine.probe_contacts))
        if self.scene != scene:
            self.scene = scene
            self.draw()

    def draw(self):
        canvas = self.canvas
        canvas.delete("all")
        width, height = canvas.winfo_width(), canvas.winfo_height()
        if self.scene is None:
            self.coordinates.configure(text="")
            canvas.create_text(width / 2, height / 2, text="Start the simulator to see the machine.",
                               fill="#c2cdd7", width=max(1, width - 12))
            return

        bounds, board, tip, plate, origin, contacts = self.scene
        (xmin, xmax), (ymin, ymax), (zmin, zmax) = bounds
        x, y, z = tip
        span = max(xmax - xmin, ymax - ymin, zmax - zmin, 1)
        unit = span * 0.044
        beam_z = max(zmax, board) + 3.7 * unit
        ca, sa = cos(self.azimuth), sin(self.azimuth)
        ce, se = cos(self.elevation), sin(self.elevation)
        toward_camera = (sa * ce, -ca * ce, se)

        def camera_point(point):
            px, py, pz = point
            return ca * px + sa * py, (sa * px - ca * py) * se - pz * ce

        faces = []

        def face(points, color):
            normal = face_normal(points)
            if normal is not None:
                faces.append((points, color, normal, None))

        def box(low, high, colors, *, top=True):
            for axis, direction in enumerate(toward_camera):
                if axis == 2 and not top:
                    continue
                other = [index for index in range(3) if index != axis]
                points = []
                for first, second in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    point = list(high if direction >= 0 else low)
                    point[other[0]] = (low, high)[first][other[0]]
                    point[other[1]] = (low, high)[second][other[1]]
                    points.append(point)
                face(points, colors[axis])

        def cylinder(radius, bottom, top, colors):
            count = 12
            ring = [(x + radius * cos(i * 2 * pi / count), y + radius * sin(i * 2 * pi / count))
                    for i in range(count)]
            for i, first in enumerate(ring):
                angle = (i + 0.5) * 2 * pi / count
                if cos(angle) * toward_camera[0] + sin(angle) * toward_camera[1] > 0:
                    second = ring[(i + 1) % count]
                    face([(*first, bottom), (*second, bottom), (*second, top), (*first, top)],
                         colors[i % 2])
            face([(*point, top) for point in ring], colors[2])

        def exposed_base(x0, x1, y0, y1):
            height = board - 0.32 * unit
            face(((x0, y0, height), (x1, y0, height), (x1, y1, height), (x0, y1, height)),
                 frame[2])

        frame = ("#344759", "#425a6e", "#566f83")
        metal = ("#758b9d", "#9bb0be", "#bccbd3")
        dark = ("#293c50", "#354b5f", "#526c81")
        box((xmin - unit, ymin - unit, board - 0.85 * unit),
            (xmax + unit, ymax + unit, board - 0.32 * unit), frame, top=False)
        # Draw only exposed base surfaces so a single large face cannot cover the slats.
        exposed_base(xmin - unit, xmin, ymin - unit, ymax + unit)
        exposed_base(xmax, xmax + unit, ymin - unit, ymax + unit)
        exposed_base(xmin, xmax, ymin - unit, ymin)
        exposed_base(xmin, xmax, ymax, ymax + unit)
        for lx, ly in product((xmin - unit, xmax + 0.35 * unit),
                              (ymin - unit, ymax + 0.35 * unit)):
            box((lx, ly, board - 3.2 * unit),
                (lx + 0.65 * unit, ly + 0.65 * unit, board - 0.85 * unit), dark)
        slat = (xmax - xmin) / 9
        for i in range(9):
            left = xmin + i * slat
            box((left, ymin, board - 0.32 * unit), (left + slat * 0.96, ymax, board),
                ("#6b533d", "#947653", "#af926b"))
            exposed_base(left + slat * 0.96, left + slat, ymin, ymax)
        for rail in (xmin - unit, xmax + unit):
            box((rail - 0.4 * unit, ymin - 1.6 * unit, board - 0.35 * unit),
                (rail + 0.4 * unit, ymax + 2.5 * unit, board + 0.42 * unit), metal)

        fixed_faces = len(faces)
        for rail in (xmin - unit, xmax + unit):
            box((rail - 0.53 * unit, y - 0.48 * unit, board + 0.29 * unit),
                (rail + 0.53 * unit, y + 1.4 * unit, board + 0.55 * unit), frame)
            box((rail - 0.5 * unit, y - 0.3 * unit, board + 0.55 * unit),
                (rail + 0.5 * unit, y + 1.25 * unit, beam_z + 0.48 * unit), dark)
        box((xmin - 1.45 * unit, y + 0.42 * unit, beam_z - 0.48 * unit),
            (xmax + 1.45 * unit, y + 1.28 * unit, beam_z + 0.48 * unit), metal)
        for rail_z in (beam_z - 0.32 * unit, beam_z + 0.25 * unit):
            box((xmin - unit, y + 0.34 * unit, rail_z),
                (xmax + unit, y + 0.42 * unit, rail_z + 0.08 * unit), dark)
        gantry_faces = len(faces)
        box((x - 0.68 * unit, y + 0.36 * unit, z + 1.05 * unit),
            (x + 0.68 * unit, y + 0.57 * unit, max(beam_z + 0.51 * unit, z + 2.7 * unit)), dark)
        cylinder(0.11 * unit, z, z + 0.63 * unit, ("#8ba9b7", "#d4e5eb", "#e2f1f6"))
        cylinder(0.23 * unit, z + 0.63 * unit, z + 0.97 * unit, dark)
        cylinder(0.43 * unit, z + 0.97 * unit, z + 2.6 * unit, metal)
        cylinder(0.44 * unit, z + 2.6 * unit, z + 2.87 * unit, dark)
        # Fit the stationary frame and the full travel of the moving assemblies.
        # Fitting their current positions would shift the bed as the gantry moves.
        projected = [camera_point(point) for points, _, _, _ in faces[:fixed_faces] for point in points]
        for points, _, _, _ in faces[fixed_faces:gantry_faces]:
            for px, py, pz in points:
                projected.extend(camera_point((px, edge + (py - y), pz)) for edge in (ymin, ymax))
        carriage_travel = product((xmin - 0.68 * unit, xmax + 0.68 * unit),
                                  (ymin - 0.44 * unit, ymax + 0.57 * unit),
                                  (zmin, beam_z + 0.51 * unit))
        projected.extend(camera_point(point) for point in carriage_travel)
        horizontal, vertical = zip(*projected)
        left, right = min(horizontal), max(horizontal)
        top, bottom = min(vertical), max(vertical)
        margin = 8
        scale = min(max(1, width - 2 * margin) / (right - left),
                    max(1, height - 2 * margin) / (bottom - top)) * self.zoom
        center_x, center_y = (left + right) / 2, (top + bottom) / 2

        def project(point):
            px, py = camera_point(point)
            return (width / 2 + (px - center_x) * scale,
                    height / 2 + (py - center_y) * scale)

        if plate is not None:
            box(plate.lower, plate.upper, ("#a36732", "#ba7f38", PLATE))

        for points, color, _, edges in paint_order(faces, toward_camera):
            pixels = [project(point) for point in points]
            canvas.create_polygon(*(coord for point in pixels for coord in point),
                                  fill=color, outline=BACKGROUND if edges is None else color, width=1)
            if edges is not None:
                for index, original in enumerate(edges):
                    if original:
                        canvas.create_line(*pixels[index - 1], *pixels[index], fill=BACKGROUND)

        def marker(point, label, color, radius):
            px, py = project(point)
            canvas.create_oval(px - radius, py - radius, px + radius, py + radius,
                               fill=color, outline=BACKGROUND, width=2)
            if not self.compact:
                canvas.create_text(px + 9, py - 8, text=label, anchor="sw", fill=color,
                                   font=("TkDefaultFont", 9, "bold"))

        marker(origin, "W0", ORIGIN, 5)
        for index, point in enumerate(contacts, start=1):
            marker(point, str(index), CONTACT, 4)
        exceeded = [f"{axis}{'−' if value < low else '+'}"
                    for axis, value, (low, high) in zip("XYZ", tip, bounds)
                    if not low <= value <= high]
        marker(tip, "Tool", COLLISION if exceeded else TOOL, 5)
        self.coordinates.configure(text=f"Machine (mm)   X {x:.3f}    Y {y:.3f}    Z {z:.3f}")
        if exceeded:
            boundary = tuple(min(high, max(low, value))
                             for value, (low, high) in zip(tip, bounds))
            canvas.create_line(*project(boundary), *project(tip), fill=COLLISION, dash=(4, 3), width=2)
            marker(boundary, "Travel limit", COLLISION, 6)
            warning = f"Collision · {'  '.join(exceeded)}"
            label = canvas.create_text(width / 2, 8, text=warning, anchor="n",
                                       fill="#ffffff", font=("TkDefaultFont", 9, "bold"))
            left, top, right, bottom = canvas.bbox(label)
            badge = canvas.create_rectangle(left - 5, top - 2, right + 5, bottom + 2,
                                            fill="#a02634", outline="")
            canvas.tag_lower(badge, label)
