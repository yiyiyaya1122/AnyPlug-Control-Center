"""Read-only three-dimensional preview of the end-effector feedback."""

from math import cos, radians, sin
from pathlib import Path

import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import QWidget
from vtkmodules.util.numpy_support import vtk_to_numpy
from vtkmodules.vtkFiltersSources import vtkCubeSource, vtkCylinderSource
from vtkmodules.vtkIOGeometry import vtkSTLReader
from vtkmodules.vtkRenderingCore import (
    vtkActor, vtkAssembly, vtkLight, vtkPolyDataMapper, vtkRenderer,
    vtkRenderWindow, vtkWindowToImageFilter,
)
import vtkmodules.vtkRenderingOpenGL2  # noqa: F401


def _actor(source, color, position=(0, 0, 0)):
    mapper = vtkPolyDataMapper()
    mapper.SetInputConnection(source.GetOutputPort())
    actor = vtkActor()
    actor.SetMapper(mapper)
    actor.SetPosition(*position)
    prop = actor.GetProperty()
    prop.SetColor(*color)
    prop.SetAmbient(.36)
    prop.SetDiffuse(.64)
    prop.SetSpecular(.38)
    prop.SetSpecularPower(34)
    return actor


def _box(size, position, color):
    source = vtkCubeSource()
    source.SetXLength(size[0])
    source.SetYLength(size[1])
    source.SetZLength(size[2])
    return _actor(source, color, position)


def _cylinder(radius, height, position, color):
    source = vtkCylinderSource()
    source.SetRadius(radius)
    source.SetHeight(height)
    source.SetResolution(40)
    source.CappingOn()
    actor = _actor(source, color, position)
    actor.RotateX(90)  # vtkCylinderSource is aligned with Y; the tool uses Z.
    return actor


def _rounded_case(width, depth, height, position, color, radius=5):
    """Extruded rounded rectangle, with all dimensions in millimetres."""
    group = vtkAssembly()
    group.AddPart(_box((width - 2*radius, depth, height), position, color))
    group.AddPart(_box((width, depth - 2*radius, height), position, color))
    for x in (-1, 1):
        for y in (-1, 1):
            group.AddPart(_cylinder(radius, height,
                                    (position[0] + x*(width/2-radius),
                                     position[1] + y*(depth/2-radius), position[2]), color))
    return group


RGIC_MESHES = Path(__file__).resolve().parent / "assets" / "rgic_35_12"


def _cad_actor(name, color):
    """Use a mesh tessellated from the supplied RGIC-35-12-O-B STEP file."""
    path = RGIC_MESHES / f"{name}.stl"
    if not path.is_file():
        raise FileNotFoundError(f"Missing RGIC CAD mesh: {path}")
    reader = vtkSTLReader()
    reader.SetFileName(str(path))
    reader.Update()
    if reader.GetOutput().GetNumberOfCells() == 0:
        raise ValueError(f"Empty RGIC CAD mesh: {path}")
    actor = _actor(reader, color)
    actor.GetProperty().SetAmbient(.72)
    actor.GetProperty().SetDiffuse(.28)
    actor.GetProperty().SetSpecular(.18)
    # STEP Y is the longitudinal tool axis; in this viewport jaws face down.
    actor.RotateX(-90)
    return actor


class ToolScene:
    """Small offscreen VTK scene; geometry never sends commands to the tool."""

    def __init__(self):
        self.renderer = vtkRenderer()
        self.renderer.SetBackground(.055, .082, .11)
        self.renderer.SetBackground2(.13, .18, .22)
        self.renderer.GradientBackgroundOn()
        self.window = vtkRenderWindow()
        self.window.SetOffScreenRendering(1)
        self.window.SetMultiSamples(4)
        self.window.AddRenderer(self.renderer)
        self.to_image = vtkWindowToImageFilter()
        self.to_image.SetInput(self.window)
        self.to_image.ReadFrontBufferOff()
        for position, intensity in (((250, -300, 400), 1.4), ((-180, 130, 180), .9)):
            light = vtkLight()
            light.SetPosition(*position)
            light.SetFocalPoint(0, 0, 0)
            light.SetIntensity(intensity)
            self.renderer.AddLight(light)
        self.kind = None
        self.jaws = ()
        self.rotor = None

    def set_tool(self, kind, value, rotation):
        kind = kind if kind in ("vacuum", "rgi") else "gripper"
        if kind != self.kind:
            self.renderer.RemoveAllViewProps()
            self.kind = kind
            self.jaws = ()
            self.rotor = None
            if kind == "vacuum":
                self.renderer.AddActor(_cylinder(20, 45, (0, 0, 15), (.73, .78, .81)))
                self.renderer.AddActor(_cylinder(13, 35, (0, 0, -25), (.34, .66, .72)))
                self.cup = _cylinder(28, 12, (0, 0, -47), (.36, .44, .48))
                self.renderer.AddActor(self.cup)
            elif kind == "gripper":
                self.renderer.AddActor(_rounded_case(52, 36, 82, (0, 0, 8),
                                                     (.68, .74, .77)))
                self.rotor = vtkAssembly()
                self.rotor.AddPart(_rounded_case(35, 29, 13, (0, 0, -40),
                                                 (.24, .33, .36), 4))
                jaws = []
                for sign in (-1, 1):
                    jaw = _rounded_case(7, 12, 38, (0, 0, -65), (.78, .83, .85), 2)
                    self.rotor.AddPart(jaw)
                    jaws.append(jaw)
                self.jaws = tuple(jaws)
                self.renderer.AddActor(self.rotor)
            else:  # RGIC-35-12
                # The STEP has four assembly components: surface-model housing,
                # rotary carrier, and two independent jaw assemblies. Keep the
                # supplied geometry intact; only tessellation and colors change.
                fixed = vtkAssembly()
                fixed.SetPosition(9.5, 0, 6.5)
                fixed.AddPart(_cad_actor("housing_center", (.53, .61, .63)))
                fixed.AddPart(_cad_actor("housing_endcaps", (.24, .28, .31)))
                self.renderer.AddActor(fixed)
                self.rotor = vtkAssembly()
                self.rotor.SetPosition(9.5, 0, 6.5)
                self.rotor.AddPart(_cad_actor("rotary_carrier", (.22, .26, .29)))
                jaws = []
                for name in ("jaw_left", "jaw_right"):
                    jaw = vtkAssembly()
                    jaw.AddPart(_cad_actor(name, (.78, .82, .83)))
                    self.rotor.AddPart(jaw)
                    jaws.append(jaw)
                self.jaws = tuple(jaws)
                self.renderer.AddActor(self.rotor)
        if self.rotor is not None:
            # 0 = open, 1 = closed. The raw RGI travel is normalized in Tool.refresh.
            grip_fraction = max(0., min(1., float(value)))
            if kind == "rgi":
                # The vendor STEP shows 13 mm open gap. Closing removes the
                # documented 12 mm total stroke, 6 mm per jaw.
                for sign, jaw in zip((1, -1), self.jaws):
                    jaw.SetPosition(sign*6*grip_fraction, 0, 0)
            else:
                gap = 28 - 17*grip_fraction
                for sign, jaw in zip((-1, 1), self.jaws):
                    jaw.SetPosition(sign*gap, 0, 0)
            self.rotor.SetOrientation(0, 0, float(rotation or 0.))
        elif kind == "vacuum":
            self.cup.GetProperty().SetColor(*((.27, .75, .79) if value else (.36, .44, .48)))

    def render(self, width, height, yaw, elevation, zoom):
        width, height = max(2, int(width)), max(2, int(height))
        self.window.SetSize(width, height)
        azimuth, altitude = radians(yaw), radians(elevation)
        distance = (470 if self.kind == "rgi" else 500) / zoom
        camera = self.renderer.GetActiveCamera()
        focus = (0, 0, 0) if self.kind == "rgi" else (20, 0, -25)
        camera.SetFocalPoint(*focus)
        camera.SetPosition(distance*cos(altitude)*cos(azimuth),
                           distance*cos(altitude)*sin(azimuth),
                           focus[2] + distance*sin(altitude))
        camera.SetViewUp(0, 0, 1)
        camera.SetViewAngle(34)
        self.renderer.ResetCameraClippingRange()
        self.window.Render()
        self.to_image.Modified()
        self.to_image.Update()
        vtk_image = self.to_image.GetOutput()
        cols, rows, _ = vtk_image.GetDimensions()
        rgb = vtk_to_numpy(vtk_image.GetPointData().GetScalars()).reshape(rows, cols, -1)[:, :, :3]
        rgb = np.ascontiguousarray(np.flipud(rgb))
        return QImage(rgb.data, cols, rows, 3 * cols, QImage.Format_RGB888).copy()


class ToolPreview(QWidget):
    """Orbitable 3D readback of the RGI gripper or a generic suction tool."""

    def __init__(self):
        super().__init__()
        self.kind, self.value, self.rotation = "", None, None
        self.scene = None
        self.image = QImage()
        self.yaw, self.elevation, self.zoom = -58., 15., 1.1
        self.drag_origin = None
        self.dirty = True
        self.setMinimumHeight(220)
        self.setToolTip("拖动旋转三维视角；滚轮缩放。模型仅显示工具反馈，不发送控制指令。")

    def update_tool(self, kind, value, rotation=None):
        state = (kind, value, rotation)
        if state != (self.kind, self.value, self.rotation):
            self.kind, self.value, self.rotation = state
            self.dirty = True
            if self.isVisible():
                self.update()

    def resizeEvent(self, event):
        self.dirty = True
        super().resizeEvent(event)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.drag_origin = event.pos()

    def mouseMoveEvent(self, event):
        if self.drag_origin is None:
            return
        delta = event.pos() - self.drag_origin
        self.drag_origin = event.pos()
        self.yaw += delta.x() * .6
        self.elevation = max(-70., min(80., self.elevation + delta.y() * .6))
        self.dirty = True
        self.update()

    def mouseReleaseEvent(self, event):
        self.drag_origin = None
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        self.zoom = max(.65, min(2.2, self.zoom * (1.001 ** event.angleDelta().y())))
        self.dirty = True
        self.update()

    def paintEvent(self, event):
        if self.dirty and self.width() > 2 and self.height() > 2:
            try:
                if self.scene is None:
                    self.scene = ToolScene()
                self.scene.set_tool(self.kind, self.value if self.value is not None else .5,
                                    self.rotation)
                self.image = self.scene.render(self.width(), self.height(), self.yaw,
                                               self.elevation, self.zoom)
            except Exception:
                self.image = QImage()
            self.dirty = False
        painter = QPainter(self)
        try:
            painter.fillRect(self.rect(), QColor("#101922"))
            if self.image.isNull():
                painter.setPen(QColor("#aebfca"))
                painter.drawText(self.rect(), Qt.AlignCenter, "3D tool preview unavailable")
            else:
                painter.drawImage(self.rect(), self.image)
                if self.value is None:
                    painter.setPen(QColor("#aebfca"))
                    painter.drawText(self.rect().adjusted(10, 10, -10, -10),
                                     Qt.AlignBottom | Qt.AlignHCenter, "Waiting for tool feedback")
        finally:
            painter.end()
