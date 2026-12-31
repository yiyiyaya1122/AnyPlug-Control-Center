"""Interactive, software-rendered previews from the installed URDF/MJCF models."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from math import cos, hypot, sin, radians
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import pyqtSignal, QLineF, QPointF, Qt, QTimer
from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

try:
    from .scene_render import VtkScene, load_visuals
except ImportError:
    VtkScene = None
    load_visuals = None


@dataclass
class Part:
    parent: str
    frame: np.ndarray
    joint: str
    axis: tuple
    meshes: tuple


def coordinates(element, field, fallback):
    value = element.get(field, fallback)
    return tuple(map(float, value.split() if isinstance(value, str) else value))


def pose(translation=(0, 0, 0), orientation=None):
    matrix = np.eye(4)
    if orientation is not None:
        matrix[:3, :3] = orientation
    matrix[:3, 3] = translation
    return matrix


def origin(element):
    if element is None:
        return np.eye(4)
    return pose(coordinates(element, "xyz", (0, 0, 0)),
                Rotation.from_euler("xyz", coordinates(element, "rpy", (0, 0, 0))).as_matrix())


def mjcf_pose(element):
    q = coordinates(element, "quat", (1, 0, 0, 0))
    return pose(coordinates(element, "pos", (0, 0, 0)),
                Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix())


@lru_cache(maxsize=32)
def hull(path):
    if path.suffix == ".obj":
        with path.open(encoding="utf-8") as file:
            vertices = np.array([list(map(float, line.split()[1:4])) for line in file if line.startswith("v ")])
    else:
        format_ = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
        vertices = np.fromfile(path, dtype=format_, offset=84)["vertices"].reshape(-1, 3)
    directions = np.array([(cos(a)*cos(b), sin(a)*cos(b), sin(b))
                           for a in np.linspace(0, 2*np.pi, 16, endpoint=False)
                           for b in np.linspace(-np.pi/2, np.pi/2, 7)])
    sample = vertices[::max(1, len(vertices)//10000)]
    points = np.unique(sample[np.argmax(np.einsum("ij,kj->ik", sample, directions), axis=0)], axis=0)
    try:
        return points[ConvexHull(points).simplices]
    except QhullError:
        lo, hi = points.min(axis=0), points.max(axis=0)
        return box(lo, hi + .001)


@lru_cache(maxsize=32)
def mesh_surface(path):
    """Build bounded, double-sided display meshes for still and interactive views."""
    try:
        from vtkmodules.util.numpy_support import vtk_to_numpy
        from vtkmodules.vtkFiltersCore import vtkPolyDataNormals, vtkQuadricClustering, vtkQuadricDecimation, vtkTriangleFilter
        from vtkmodules.vtkIOGeometry import vtkOBJReader, vtkSTLReader
    except ImportError:
        faces = hull(path)
        return faces, False, faces

    if not path.is_file():
        raise FileNotFoundError(path)
    reader = vtkOBJReader() if path.suffix == ".obj" else vtkSTLReader()
    reader.SetFileName(str(path))
    triangle = vtkTriangleFilter()
    triangle.SetInputConnection(reader.GetOutputPort())
    triangle.Update()

    def simplify(data, budget):
        count = data.GetNumberOfPolys()
        if count <= budget:
            return data
        decimator = vtkQuadricDecimation()
        decimator.SetInputData(data)
        decimator.SetTargetReduction(1.0 - budget/count)
        decimator.Update()
        decimated = decimator.GetOutput()
        if 0 < decimated.GetNumberOfPolys() <= budget:
            return decimated

        # Quadric decimation cannot hit its target on some open/disconnected vendor covers.
        # Spatial clustering provides a second reducer with a hard, checked face budget.
        bounds = np.asarray(data.GetBounds()).reshape(3, 2)
        extent = bounds[:, 1] - bounds[:, 0]
        if max(extent) <= 0:
            return None
        for divisions in (22, 17, 13, 9, 6, 4, 3):
            reducer = vtkQuadricClustering()
            reducer.SetInputData(data)
            reducer.SetNumberOfDivisions(*[max(2, round(divisions*v/max(extent))) for v in extent])
            reducer.Update()
            reduced = reducer.GetOutput()
            if 0 < reduced.GetNumberOfPolys() <= budget:
                return reduced
        return None

    def triangles(data):
        if data is None or not data.GetNumberOfPolys():
            return hull(path)
        oriented = vtkPolyDataNormals()
        oriented.SetInputData(data)
        oriented.ConsistencyOn()
        oriented.SplittingOff()
        oriented.Update()
        output = oriented.GetOutput()
        vertices = vtk_to_numpy(output.GetPoints().GetData())
        indices = vtk_to_numpy(output.GetPolys().GetConnectivityArray()).reshape(-1, 3)
        return vertices[indices].copy()

    still = simplify(triangle.GetOutput(), 520)
    motion = simplify(still, 100) if still is not None else None
    return triangles(still), still is not None, triangles(motion)


@lru_cache(maxsize=6)
def load_model(root, model):
    if model == "flexiv_rizon4":
        model_path = root / model / "flexiv_rizon4.xml"
        doc = ET.parse(model_path).getroot()
        meshes = {
            Path(mesh.attrib["file"]).stem: model_path.parent / "assets" / mesh.attrib["file"]
            for mesh in doc.findall("asset/mesh")
        }
        parts = {}
        def read_body(body, parent):
            key = body.attrib["name"]
            joint = body.find("joint")
            shapes = tuple((mesh_surface(meshes[geom.attrib["mesh"]]), mjcf_pose(geom),
                            "#dce9f0" if geom.get("material") == "cover" else "#627d8b")
                           for geom in body.findall("geom") if geom.get("mesh") in meshes)
            parts[key] = Part(parent, mjcf_pose(body), joint.get("name", "") if joint is not None else "",
                              coordinates(joint, "axis", (0, 0, 1)) if joint is not None else (0, 0, 1), shapes)
            for child in body.findall("body"):
                read_body(child, key)
        for body in doc.findall("worldbody/body"):
            read_body(body, "")
        return parts
    if model in ("dobot_pulsa7", "aubo_is7"):
        # The iS7 URDF provides metre-scale STL geometry in its collision elements.
        aubo = model == "aubo_is7"
        path = root / "aubo_is7_p0/urdf/aubo_iS7_P0.urdf" if aubo else root / model / "pulsa7.urdf"
        meshes = root / "aubo_is7_p0/meshes" if aubo else path.parent / "meshes"
        doc = ET.parse(path).getroot()
        joints = {joint.find("child").attrib["link"]: joint for joint in doc.findall("joint")}
        parts = {}
        for link in doc.findall("link"):
            name = link.attrib["name"]
            shapes = []
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                if mesh is None:
                    continue
                mesh_path = meshes / Path(mesh.attrib["filename"]).name
                color = "#c5d5df" if name != "base_link" else "#617485"
                if aubo:
                    mesh_path = meshes / Path(*Path(mesh.attrib["filename"]).parts[-2:])
                    rgba = coordinates(visual.find("material/color"), "rgba", (0.72, 0.78, 0.82, 1))
                    color = QColor.fromRgbF(*rgba).name()
                shapes.append((mesh_surface(mesh_path), origin(visual.find("origin")), color))
            joint = joints.get(name)
            node = joint.find("axis") if joint is not None else None
            parts[name] = Part(joint.find("parent").attrib["link"] if joint is not None else "",
                               origin(joint.find("origin")) if joint is not None else np.eye(4),
                               joint.get("name", "") if joint is not None and joint.get("type") == "revolute" else "",
                               coordinates(node, "xyz", (1, 0, 0)) if node is not None else (0, 0, 1),
                               tuple(shapes))
        return parts
    return {}


def box(lo, hi):
    x, y, z = lo
    X, Y, Z = hi
    corners = np.array([(x, y, z), (X, y, z), (X, Y, z), (x, Y, z),
                        (x, y, Z), (X, y, Z), (X, Y, Z), (x, Y, Z)])
    sides = [(0,1,2,3), (4,5,6,7), (0,1,5,4), (1,2,6,5), (2,3,7,6), (3,0,4,7)]
    faces = np.array([triangle for a, b, c, d in sides for triangle in ((a,b,c),(a,c,d))])
    return corners[faces]


def transform(vertices, matrix):
    return np.einsum("...j,ij->...i", vertices, matrix[:3, :3]) + matrix[:3, 3]


@lru_cache(maxsize=1024)
def shade(color, index):
    return QBrush(QColor(color).darker(10000 // index))


GRID = np.asarray([line for index in np.arange(-3, 3.1, .2) for line in
                   ([(index, -3, 0), (index, 3, 0)], [(-3, index, 0), (3, index, 0)])])


_geometry_loader = ThreadPoolExecutor(max_workers=1, thread_name_prefix="robot-model")


@lru_cache(maxsize=4)
def request_model(root, model):
    return _geometry_loader.submit(load_model, root, model)


class RobotScene(QWidget):
    view_changed = pyqtSignal()

    def __init__(self, models, station=False):
        super().__init__()
        self.models = models
        self.station = station
        self.parts, self.positions = {}, {}
        self.step_frame = "Base"
        self.model = ""
        self.live_tcp = None
        self.mode = ""
        self.layers = {"Robot", "Workcell", "Axes", "Target"}
        self.drag_origin = None
        self.fast = False
        self.moving = False
        self.robot_cache = {}
        self.frame_timer = QTimer(self, interval=16, singleShot=True)
        self.frame_timer.timeout.connect(self.update)
        self.detail_timer = QTimer(self, interval=140, singleShot=True)
        self.detail_timer.timeout.connect(self.end_interaction)
        self.motion_timer = QTimer(self, interval=190, singleShot=True)
        self.motion_timer.timeout.connect(self.end_motion)
        self.error = ""
        self.pending = None
        self.loader_timer = QTimer(self, interval=35)
        self.loader_timer.timeout.connect(self.poll_model)
        self.line_pos = 0.
        self.visuals = []
        self.vtk_scene = None
        if VtkScene is not None:
            try:
                self.vtk_scene = VtkScene()
                self.vtk_scene.set_station(station)
            except Exception as error:
                self.vtk_scene = None
                self.error = str(error)
        self.reset()
        self.setMinimumSize(250, 210)

    def request_frame(self):
        if self.isVisible() and not self.frame_timer.isActive():
            self.frame_timer.start()

    def begin_interaction(self):
        self.detail_timer.stop()
        self.fast = True
        self.request_frame()

    def end_interaction(self):
        self.detail_timer.stop()
        self.fast = False
        self.request_frame()

    def end_motion(self):
        self.moving = False
        self.request_frame()

    def reset(self):
        self.azimuth, self.elevation = ((-128., 19.) if self.station else
                                        (12., 20.) if self.model == "aubo_is7" else (-114., 16.))
        self.zoom = 1.
        self.pan = QPointF()
        self.update()
        self.view_changed.emit()

    def view(self, name):
        self.reset()
        if name == "Top":
            self.elevation = 89.9
        elif name == "Side":
            self.azimuth, self.elevation = -90, 0
        self.update()
        self.view_changed.emit()

    def set_step_frame(self, name):
        if name not in ("Base", "View", "Tool"):
            raise ValueError("Unknown step frame")
        self.step_frame = name
        self.request_frame()

    def step_rotation(self, name):
        """Columns are the selected step axes expressed in controller Base."""
        if name == "Base":
            return np.eye(3)
        if name == "Tool":
            if self.live_tcp is None:
                raise ValueError("TCP feedback unavailable")
            return self.live_tcp[:3, :3].copy()
        if name == "View":
            # Ground-plane observer frame: X towards viewer, Y screen-right, Z Base-up.
            # Elevation changes the camera projection, not the physical vertical axis.
            return Rotation.from_euler("z", self.azimuth, degrees=True).as_matrix()
        raise ValueError("Unknown step frame")

    def set_tcp_pose(self, values):
        """Controller Base -> active TCP. AUBO reports XYZ metres and RPY radians."""
        frame = None
        if values is not None:
            v = np.asarray(values, dtype=float)
            if v.shape == (6,) and np.all(np.isfinite(v)):
                frame = pose(v[:3], Rotation.from_euler("xyz", v[3:]).as_matrix())
        changed = ((frame is None) != (self.live_tcp is None) or
                   frame is not None and (self.live_tcp is None or
                   not np.allclose(frame, self.live_tcp, atol=1e-6, rtol=0)))
        self.live_tcp = frame
        if changed:
            self.request_frame()

    def set_state(self, device, positions, mode, line_pos=0.):
        model = device.model if device else ""
        new_positions = ({name: round(angle, 4) for name, angle in zip(device.joint_names, positions)}
                         if device and positions is not None else {})
        new_line = line_pos if self.station else 0.
        changed = (model != self.model or self.positions != new_positions
                   or self.mode != mode or abs(new_line - self.line_pos) >= .001)
        if not changed:
            return
        if model == self.model and (new_positions != self.positions or abs(new_line - self.line_pos) >= .001):
            if self.positions or self.line_pos != new_line:
                self.moving = True
                self.motion_timer.start()
        if self.model != model:
            self.live_tcp = None
            self.motion_timer.stop()
            self.moving = False
            self.model, self.error, self.parts = model, "", {}
            if model == "aubo_is7" and not self.station:
                self.reset()
            self.robot_cache.clear()
            self.visuals = []
            if self.vtk_scene is not None:
                self.vtk_scene.set_robot(model, [])
            self.pending = request_model(self.models, model) if model in ("flexiv_rizon4", "dobot_pulsa7", "aubo_is7") else None
            if self.pending is not None:
                self.loader_timer.start()
                self.poll_model()
            else:
                self.loader_timer.stop()
        if self.positions != new_positions:
            self.robot_cache.clear()
        self.positions, self.mode, self.line_pos = new_positions, mode, new_line
        self.request_frame()

    def poll_model(self):
        if self.pending is None or not self.pending.done():
            return
        try:
            self.parts = self.pending.result()
            self.robot_cache.clear()
            if self.vtk_scene is not None and load_visuals is not None:
                self.visuals = load_visuals(self.models, self.model)
                self.vtk_scene.set_robot(self.model, self.visuals)
        except (OSError, ValueError, ET.ParseError, RuntimeError) as error:
            self.error = str(error)
            self.vtk_scene = None
        finally:
            self.pending = None
            self.loader_timer.stop()
        self.setToolTip(self.error)
        self.update()

    def mousePressEvent(self, event):
        self.drag_origin = event.pos()
        self.begin_interaction()

    def mouseMoveEvent(self, event):
        if self.drag_origin is None:
            return
        delta = event.pos() - self.drag_origin
        self.drag_origin = event.pos()
        if event.buttons() & Qt.RightButton:
            self.pan += QPointF(delta)
        else:
            self.azimuth += delta.x() * .5
            self.elevation = max(-80, min(89.9, self.elevation + delta.y()*.5))
            self.view_changed.emit()
        self.request_frame()

    def mouseReleaseEvent(self, _event):
        self.drag_origin = None
        self.detail_timer.start()

    def wheelEvent(self, event):
        self.begin_interaction()
        self.zoom = min(8., max(.35, self.zoom * (1.0015 ** event.angleDelta().y())))
        self.detail_timer.start()

    def _station(self):
        offset = (self.line_pos % 1.65) - .55
        return [
            ((-.23, -.24, -.09), (.23, .24, 0), "#354656"),
            ((.70, -1.05, .09), (1.62, 1.07, .19), "#324655"),
            ((.75, -1.05, .19), (1.57, 1.07, .22), "#203841"),
            ((.73, -1.06, 1.29), (1.48, 1.05, 1.35), "#334b58"),
            ((.63, -.93, 0), (.69, -.87, 1.4), "#526775"),
            ((1.64, .87, 0), (1.7, .93, 1.4), "#526775"),
            ((.91, offset-.24, .22), (1.38, offset+.24, .83), "#a5b7c1"),
            ((.91, offset-.2, .79), (1.38, offset+.2, .85), "#d8e6e9"),
            ((.90, offset-.07, 1.14), (1.02, offset+.07, 1.29), "#5c8f89"),
            ((.876, offset-.043, 1.173), (.902, offset+.043, 1.26), "#c1dfd4"),
        ]

    def _projector(self):
        a, b = radians(self.azimuth), radians(self.elevation)
        forward = np.array([cos(a)*cos(b), sin(a)*cos(b), sin(b)])
        right = np.array([-sin(a), cos(a), 0])
        up = np.cross(forward, right)
        center = np.array([.63 if self.station else 0., 0, .48 if self.model == "aubo_is7" and not self.station else .66])
        scale = min(self.width() / (2.9 if self.station else 1.55), self.height() / 1.75) * self.zoom
        origin_ = [self.width()*.5 + self.pan.x(), self.height()*.49 + self.pan.y()]
        def project(vertices):
            locations = vertices - center
            depth = np.einsum("...j,j->...", locations, forward)
            perspective = 4.8 / np.maximum(1., 4.8 - depth)
            horizontal = np.einsum("...j,j->...", locations, right)
            vertical = np.einsum("...j,j->...", locations, up)
            return np.stack([origin_[0] + horizontal*scale*perspective,
                             origin_[1] - vertical*scale*perspective], axis=-1), depth
        return project, forward

    def _vtk_projector(self):
        renderer = self.vtk_scene.renderer
        height = self.height()

        def project(vertices):
            points = np.asarray(vertices, dtype=float).reshape(-1, 3)
            pixels = np.empty((len(points), 2))
            depths = np.empty(len(points))
            for index, (x, y, z) in enumerate(points):
                renderer.SetWorldPoint(float(x), float(y), float(z), 1.0)
                renderer.WorldToDisplay()
                display_x, display_y, display_z = renderer.GetDisplayPoint()
                pixels[index] = (display_x, height - display_y)
                depths[index] = display_z
            return pixels, depths
        return project, None

    def _frames(self):
        # The PULSA CAD base faces opposite the controller's user=0 frame.
        # Rotate the rendered model about Z without altering reported joints or commands.
        base = np.diag([-1., -1., 1., 1.]) if self.model == "dobot_pulsa7" else np.eye(4)
        frames = {"": base}
        def place(name):
            if name in frames:
                return frames[name]
            part = self.parts[name]
            angle = self.positions.get(part.joint, 0.)
            rot = Rotation.from_rotvec(np.array(part.axis)*angle).as_matrix()
            frame = place(part.parent) @ part.frame @ pose(orientation=rot)
            frames[name] = frame
            return frame
        for name in self.parts:
            place(name)
        return frames

    def _mesh_axis_extent(self, name, axis=2):
        part = self.parts.get(name)
        if part is None:
            return 0.
        extent = 0.
        for (vertices, _surface, _interactive), local_frame, _color in part.meshes:
            points = transform(np.asarray(vertices).reshape(-1, 3), local_frame)
            if len(points):
                extent = max(extent, float(points[:, axis].max()))
        return extent

    def _flange_frame(self, frames=None):
        frames = self._frames() if frames is None else frames
        if "flange" in frames:
            return frames["flange"]
        if "link7" in frames:
            # Flexiv link7 origin is the wrist joint; the flange face is at the mesh tip.
            frame = np.array(frames["link7"], copy=True)
            frame[:3, 3] += frame[:3, 2] * (self._mesh_axis_extent("link7") or .081)
            return frame
        if self.model == "aubo_is7" and "wrist3_Link" in frames:
            return frames["wrist3_Link"]
        if "link_6" in frames:
            return frames["link_6"]
        return None

    def _robot(self):
        low_detail = self.fast or self.moving
        if low_detail in self.robot_cache:
            return self.robot_cache[low_detail]
        frames = self._frames()
        geometry = []
        for name, part in self.parts.items():
            frame = frames[name]
            for (vertices, surface, interactive), local_frame, color in part.meshes:
                mesh = interactive if low_detail else vertices
                geometry.append((transform(mesh, frame @ local_frame), color, surface))
        self.robot_cache[low_detail] = geometry
        return geometry

    def paintEvent(self, _event):
        painter = QPainter(self)
        try:
            self.draw_scene(painter)
        finally:
            painter.end()

    def draw_scene(self, painter):
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#101922"))
        if self.vtk_scene is not None:
            self._draw_vtk(painter)
            return
        project, forward = self._projector()
        painter.setPen(QPen(QColor("#243443"), 1))
        grid, _ = project(GRID)
        painter.drawLines([QLineF(QPointF(*start), QPointF(*end)) for start, end in grid])
        geometry = list(self._robot()) if "Robot" in self.layers and self.parts else []
        if self.station and "Workcell" in self.layers:
            for low, high, color in self._station():
                # Subdivide long surfaces so depth ordering stays local around the washer.
                edges = np.linspace(low[1], high[1], max(2, int((high[1] - low[1])/.18) + 1))
                for start, end in zip(edges, edges[1:]):
                    geometry.append((box((low[0], start, low[2]), (high[0], end, high[2])), color, False))
            offset = (self.line_pos % 1.65) - .55
            angles = np.linspace(0, 2*np.pi, 25)
            for x, radius, color in ((.901, .175, "#556e7c"), (.896, .128, "#202e3a")):
                curve = np.array([(x, offset + radius*cos(a), .51 + radius*sin(a)) for a in angles])
                center = np.tile([x, offset, .51], (24, 1))
                geometry.append((np.stack((center, curve[:-1], curve[1:]), axis=1), color, False))
        triangles = []
        for faces, color, surface in geometry:
            pixels, depths = project(faces)
            normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
            centers = faces.mean(axis=1)
            winding = np.einsum("ij,ij->i", normals, centers - centers.mean(axis=0))
            if not surface:
                normals[winding < -1e-12] *= -1
            # Several vendor cover meshes are open shells with mixed winding.
            keep = np.ones(len(faces), dtype=bool) if surface else (
                (np.einsum("ij,j->i", normals, forward) > 0) | (np.abs(winding) < 1e-12))
            normals = normals[keep]
            lengths = np.linalg.norm(normals, axis=1)
            lighting = np.einsum("ij,j->i", normals, [-.65, -.38, .65]) / np.maximum(lengths, 1e-8)
            brightness = .62 + .38 * (np.abs(lighting) if surface else np.clip(lighting, 0, 1))
            triangles.extend(zip(depths[keep].mean(axis=1), pixels[keep], brightness, [color]*len(normals)))
        painter.setPen(Qt.NoPen)
        painter.setRenderHint(QPainter.Antialiasing, False)
        last_shade = None
        for _, vertices, brightness, color in sorted(triangles, key=lambda triangle: triangle[0]):
            current_shade = (color, max(1, round(100*brightness/3)*3))
            if current_shade != last_shade:
                painter.setBrush(shade(*current_shade))
                last_shade = current_shade
            painter.drawPolygon(QPolygonF([QPointF(*point) for point in vertices]))
        painter.setRenderHint(QPainter.Antialiasing)
        self._draw_overlays(painter, project)

    def _draw_vtk(self, painter):
        try:
            if self.parts:
                self.vtk_scene.update_robot(self._frames(), "Robot" in self.layers)
            self.vtk_scene.set_station(self.station)
            self.vtk_scene.update_station("Workcell" in self.layers, self.line_pos)
            self.vtk_scene.set_layers(self.layers, self.station)
            image = self.vtk_scene.render(self.width(), self.height(), self.azimuth, self.elevation,
                                          self.zoom, self.pan, self.station)
            painter.drawImage(self.rect(), image)
        except Exception as error:
            self.error = str(error)
            self.vtk_scene = None
            self.draw_scene(painter)
            return
        project, _ = self._vtk_projector()
        self._draw_overlays(painter, project)

    def _draw_arrow(self, painter, start, tip, color, width):
        delta = tip - start
        length = hypot(delta.x(), delta.y())
        if length < 5:
            return
        direction = QPointF(delta.x() / length, delta.y() / length)
        normal = QPointF(-direction.y(), direction.x())
        head = min(12., max(8., length * .28))
        wing = head * .46
        base = tip - direction * head
        shaft = tip - direction * (head * .62)
        halo = QPen(QColor(10, 16, 22, 200), width + 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(halo)
        painter.drawLine(start, shaft)
        pen = QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen)
        painter.drawLine(start, shaft)
        arrow = QPolygonF((tip, base + normal * wing, base - normal * wing))
        painter.setPen(QPen(QColor(10, 16, 22, 210), 1.15, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.setBrush(QColor(color))
        painter.drawPolygon(arrow)

    def _draw_axis_label(self, painter, tip, start, text, color, size):
        delta = tip - start
        length = hypot(delta.x(), delta.y()) or 1.
        direction = QPointF(delta.x() / length, delta.y() / length)
        normal = QPointF(-direction.y(), direction.x())
        anchor = tip + direction * 7 + normal * 5
        font = QFont("DejaVu Sans", size)
        font.setWeight(QFont.DemiBold)
        path = QPainterPath()
        path.addText(anchor, font, text)
        painter.setPen(QPen(QColor(10, 16, 22, 220), 1.9, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.setBrush(Qt.NoBrush)
        painter.drawPath(path)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(color))
        painter.drawPath(path)

    def _draw_frame_axes(self, painter, project, frame, length, labels=True, width=2.6, font_size=10):
        origin = frame[:3, 3]
        axes = np.stack((
            origin,
            origin + frame[:3, 0] * length,
            origin + frame[:3, 1] * length,
            origin + frame[:3, 2] * length,
        ))
        positions, depths = project(axes)
        start = QPointF(*positions[0])
        colors = ("#ff7380", "#4fd6a0", "#62b0ff")
        names = ("X", "Y", "Z")
        # VTK display Z grows with distance; the software projector depth grows toward the camera.
        far_first = self.vtk_scene is not None
        order = sorted(range(3), key=lambda index: depths[index + 1], reverse=far_first)
        painter.setBrush(Qt.NoBrush)
        for index in order:
            tip = QPointF(*positions[index + 1])
            self._draw_arrow(painter, start, tip, colors[index], width)
            if labels and (self.model != "aubo_is7" or hypot(tip.x() - start.x(), tip.y() - start.y()) >= 12):
                self._draw_axis_label(painter, tip, start, names[index], colors[index], font_size)
        painter.setPen(QPen(QColor(10, 16, 22, 220), 1.4))
        painter.setBrush(QColor("#f3f7fa"))
        painter.drawEllipse(start, 3.0, 3.0)

    def _draw_frame_name(self, painter, project, frame, text):
        points, _ = project(np.asarray([frame[:3, 3]]))
        point = QPointF(*points[0]) + QPointF(9, 18)
        painter.setFont(QFont("DejaVu Sans", 9, QFont.Bold))
        painter.setPen(QPen(QColor("#091118"), 3))
        painter.drawText(point + QPointF(1, 1), text)
        painter.setPen(QColor("#eaf6ff"))
        painter.drawText(point, text)

    def _draw_overlays(self, painter, project):
        painter.setRenderHint(QPainter.Antialiasing)
        if "Axes" in self.layers:
            if self.model == "aubo_is7":
                frames = self._frames()
                base = frames.get("base_link", np.eye(4))
                # Draw controller Base at the robot's actual mounting origin.
                self._draw_frame_axes(painter, project, base, .17, font_size=11)
                frame = self._flange_frame(frames) if self.mode == "offline_target" else self.live_tcp
                if frame is not None:
                    self._draw_frame_axes(painter, project, frame, .14, width=2.2, font_size=9)
            else:
                self._draw_frame_axes(painter, project, np.eye(4), .22, font_size=11)
                self._draw_frame_name(painter, project, np.eye(4), "Base")
                frame = self._flange_frame()
                if frame is not None:
                    self._draw_frame_axes(painter, project, frame, .10, width=2.2, font_size=9)
                    self._draw_frame_name(painter, project, frame, "Flange")
        if self.station and "Target" in self.layers:
            pos, _ = project(np.array([(.88, (self.line_pos % 1.65)-.55, .50)]))
            center = QPointF(*pos[0])
            painter.setPen(QPen(QColor("#58edbb"), 2))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(center, 8, 8)
            painter.drawText(center + QPointF(13, -7), "Socket target")
        painter.setPen(QColor("#75dbe9"))
        painter.setFont(QFont("DejaVu Sans Mono", 9))
        painter.drawText(14, 23, "WORKCELL PREVIEW" if self.station else "KINEMATIC PREVIEW")
        painter.setPen(QColor("#99aabd"))
        if self.vtk_scene is not None:
            asset_label = "CAD mesh"
        else:
            surface = any(mesh[0][1] for part in self.parts.values() for mesh in part.meshes)
            asset_label = "Mesh surface" if surface else "Convex preview"
        status = f"{asset_label} · Live joint feedback" if self.positions else f"{asset_label} · No joint feedback"
        if self.model == "aubo_is7" and self.mode != "offline_target":
            status = "P0 CAD · " + ("Live joint feedback" if self.live_tcp is not None else "TCP feedback unavailable")
        if self.mode == "offline_target":
            status = f"{asset_label} · Offline target"
        if self.pending is not None:
            status = "Loading model geometry"
        elif not self.parts:
            status = "Model unavailable" if self.model else "Waiting for model selection"
        painter.drawText(14, self.height()-14, status)
