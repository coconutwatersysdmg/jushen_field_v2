"""Full-resolution Qt/VTK point cloud view, using the annotation tool's camera controls."""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import QWidget
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
import vtkmodules.vtkInteractionStyle
import vtkmodules.vtkRenderingOpenGL2
from vtkmodules.vtkCommonCore import vtkPoints
from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
from vtkmodules.vtkInteractionStyle import vtkInteractorStyleTrackballCamera
from vtkmodules.vtkRenderingCore import (vtkActor, vtkBillboardTextActor3D, vtkPointPicker,
    vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkRenderWindowInteractor, vtkWindowToImageFilter)
from lidar_view_overlays import (board_kind, draw_board_schematic, draw_world_axes,
    overlay_rects, project_world_axes, world_axes_in_cloud)

LABEL_NAMES = ('0 底盘', '1 前挡板/车头', '2 单板/高板', '3 低板', '4 连接结构')
LABEL_COLORS = ('#203fc0', '#df2b35', '#0a914c', '#b58d00', '#d12894')


class LidarCloudView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        # Keep VTK's native OpenGL window outside the Qt widget hierarchy.
        # A native QVTK child can turn the QQuickWidget digital twin black.
        # GPU rendering remains in VTK; this ordinary QWidget paints its image.
        self._window = vtkRenderWindow()
        self._window.SetOffScreenRendering(1)
        self._interactor = vtkRenderWindowInteractor()
        self._interactor.SetRenderWindow(self._window)
        self._image = QImage()
        self._capture = vtkWindowToImageFilter()
        self._capture.SetInput(self._window)
        self._capture.SetInputBufferTypeToRGBA()
        self._capture.ReadFrontBufferOff()
        self._capture.ShouldRerenderOff()
        self.setMinimumSize(200, 160)
        self.setStyleSheet('background: #eaf2fa;')
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.renderer = vtkRenderer()
        self.renderer.SetBackground(.92, .95, .98)
        self.renderer.SetBackground2(.78, .85, .92)
        self.renderer.GradientBackgroundOn()
        self.GetRenderWindow().AddRenderer(self.renderer)
        self.GetRenderWindow().SetMultiSamples(0)
        self.GetRenderWindow().GetInteractor().SetInteractorStyle(vtkInteractorStyleTrackballCamera())
        self.renderer.GetActiveCamera().ParallelProjectionOn()
        self.origin = np.zeros(3)
        self.actors, self.corner_actors = {}, []
        self.point_count = 0
        self.point_size = 2
        self._refs = []
        self._navigation = None
        self._board_kind = None
        self._world_yaw = None
        # Read the packaged calibration without importing/loading the models.
        try:
            calibration = json.loads((Path(__file__).resolve().parent /
                'algorithm_modules/lidar_point_cloud_module/runtime_manifest.json').read_text(encoding='utf-8'))
            self._world_yaw = float(calibration['world_yaw_deg'])
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def set_result_metadata(self, result):
        self._board_kind = board_kind(result)
        self.update()

    def world_axis_projection(self):
        if self._world_yaw is None:return None
        camera = self.renderer.GetActiveCamera()
        basis = world_axes_in_cloud(self._world_yaw)
        return project_world_axes(basis,camera.GetPosition(),camera.GetFocalPoint(),camera.GetViewUp())

    def GetRenderWindow(self):
        return self._window

    def _render_scene(self):
        if getattr(self, '_finalized', False) or not self.point_count:
            self.update(); return
        ratio = self.devicePixelRatioF()
        self._window.SetSize(max(1, int(self.width()*ratio)), max(1, int(self.height()*ratio)))
        self._window.Render()
        self._capture.Modified(); self._capture.Update()
        output = self._capture.GetOutput()
        width, height, _ = output.GetDimensions()
        pixels = np.ascontiguousarray(vtk_to_numpy(output.GetPointData().GetScalars()).reshape(height, width, 4)[::-1])
        self._image = QImage(pixels.data, width, height, pixels.strides[0], QImage.Format.Format_RGBA8888).copy()
        self._image.setDevicePixelRatio(ratio)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#eaf2fa'))
        if not self._image.isNull():
            painter.drawImage(self.rect(), self._image)
        if self.point_count:
            axes_rect, schematic_rect = overlay_rects(self.width(),self.height())
            draw_world_axes(painter,axes_rect,self.world_axis_projection())
            draw_board_schematic(painter,schematic_rect,self._board_kind)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'point_count') and self.point_count and self.isVisible():
            self._render_scene()

    def showEvent(self, event):
        super().showEvent(event)
        if self.point_count:
            self._render_scene()

    def clear_cloud(self):
        self.renderer.RemoveAllViewProps()
        self.actors.clear(); self.corner_actors.clear(); self._refs.clear()
        self.point_count = 0; self._image = QImage(); self.update()
        self._board_kind = None

    def Finalize(self):
        self._window.Finalize()

    def _actor(self, xyz, color, size):
        coordinates = np.ascontiguousarray(xyz, dtype=np.float64)
        offsets = np.arange(len(xyz) + 1, dtype=np.int64)
        indices = np.arange(len(xyz), dtype=np.int64)
        points = vtkPoints()
        points.SetData(numpy_to_vtk(coordinates, deep=False))
        cells = vtkCellArray()
        cells.SetData(numpy_to_vtkIdTypeArray(offsets, deep=False), numpy_to_vtkIdTypeArray(indices, deep=False))
        poly = vtkPolyData(); poly.SetPoints(points); poly.SetVerts(cells)
        mapper = vtkPolyDataMapper(); mapper.SetInputData(poly); mapper.ScalarVisibilityOff()
        actor = vtkActor(); actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*color)
        actor.GetProperty().SetPointSize(size)
        actor.GetProperty().LightingOff()
        actor.GetShaderProperty().AddFragmentShaderReplacement(
            '//VTK::Color::Impl', True,
            '//VTK::Color::Impl\nvec2 p = gl_PointCoord - vec2(0.5);\nif(dot(p,p)>0.25) discard;\n', False)
        self._refs.append((coordinates, offsets, indices, poly))
        self.renderer.AddActor(actor)
        return actor

    def set_cloud(self, xyz, labels, *, reset=True):
        xyz = np.asarray(xyz, dtype=np.float64)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz) or not np.isfinite(xyz).all():
            raise ValueError('三维点云必须是非空、有限的[N,3]真实XYZ')
        labels = np.asarray(labels)
        if labels.shape != (len(xyz),) or not np.isin(labels, range(5)).all():
            raise ValueError('标签必须逐点对应，范围0～4')
        self.renderer.RemoveAllViewProps()
        self.actors, self.corner_actors, self._refs = {}, [], []
        self.origin = np.mean(xyz, axis=0)
        self.point_count = len(xyz)
        # Center only for rendering precision. Every source row is retained;
        # no voxelization, synthetic points, sampling, or coordinate rounding.
        for key, color in enumerate(LABEL_COLORS):
            mask = labels == key
            if mask.any():
                rgb = tuple(int(color[i:i+2], 16) / 255 for i in (1, 3, 5))
                self.actors[key] = self._actor(xyz[mask] - self.origin, rgb, self.point_size)
        if reset:
            self.set_view('立体')
        else:
            self._render_scene()

    def set_view(self, view):
        vectors = {'立体': (1., -1., .8), '顶视': (0., 0., 1.), '底视': (0., 0., -1.),
                   '前视': (0., -1., 0.), '后视': (0., 1., 0.), '左视': (-1., 0., 0.), '右视': (1., 0., 0.)}
        camera = self.renderer.GetActiveCamera()
        camera.SetFocalPoint(0., 0., 0.)
        camera.SetPosition(*vectors[view])
        camera.SetViewUp(*( (0., 1., 0.) if view in ('顶视', '底视') else (0., 0., 1.) ))
        self.renderer.ResetCamera()
        self.renderer.ResetCameraClippingRange()
        self._render_scene()

    def set_label_visible(self, label, visible):
        if label in self.actors:
            self.actors[label].SetVisibility(visible)
            self._render_scene()

    def set_point_size(self, value):
        self.point_size = value
        for actor in self.actors.values():
            actor.GetProperty().SetPointSize(value)
        self._render_scene()

    def show_corners(self, boards):
        for actor in self.corner_actors:
            self.renderer.RemoveViewProp(actor)
        self.corner_actors = []
        for board in boards:
            xyz = np.asarray(board.get('radar_corners_xyz_mm') or [], dtype=np.float64)
            ids = board.get('corner_ids') or []
            if xyz.shape != (4, 3) or len(ids) != 4:
                continue
            local = xyz - self.origin
            actor = self._actor(local, (.06, .12, .22), 9)
            self.corner_actors.append(actor)
            for name, point in zip(ids, local):
                text = vtkBillboardTextActor3D(); text.SetInput(str(name)); text.SetPosition(*point)
                text.GetTextProperty().SetColor(.06, .12, .22)
                text.GetTextProperty().SetFontSize(17); text.GetTextProperty().BoldOn()
                text.GetTextProperty().ShadowOff()
                if hasattr(text, 'SetDisplayOffset'):
                    text.SetDisplayOffset(6, -16 if str(name) in ('P5','P6','P7','P8') else 10)
                self.renderer.AddActor(text); self.corner_actors.append(text)
        self._render_scene()

    def set_corners_visible(self, visible):
        for actor in self.corner_actors:
            actor.SetVisibility(visible)
        self._render_scene()

    def mousePressEvent(self, event):
        if event.button() in (Qt.MouseButton.LeftButton, Qt.MouseButton.MiddleButton, Qt.MouseButton.RightButton):
            self.setFocus()
            point = (event.position().x(), event.position().y())
            pan = event.button() == Qt.MouseButton.MiddleButton or bool(event.modifiers() & Qt.KeyboardModifier.ShiftModifier)
            self._navigation = (point, pan)
            event.accept(); return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._navigation is not None and self.point_count:
            previous, pan = self._navigation
            current = (event.position().x(), event.position().y())
            camera = self.renderer.GetActiveCamera()
            if pan:
                self.renderer.SetWorldPoint(*camera.GetFocalPoint(), 1.)
                self.renderer.WorldToDisplay(); depth = self.renderer.GetDisplayPoint()[2]
                rw, rh = self.GetRenderWindow().GetSize()
                def world(point):
                    self.renderer.SetDisplayPoint(point[0]*rw/max(1,self.width()), (self.height()-point[1])*rh/max(1,self.height()), depth)
                    self.renderer.DisplayToWorld(); value = np.array(self.renderer.GetWorldPoint())
                    return value[:3]/value[3]
                shift = world(previous)-world(current)
                camera.SetPosition(*(np.array(camera.GetPosition())+shift))
                camera.SetFocalPoint(*(np.array(camera.GetFocalPoint())+shift))
            else:
                camera.Azimuth(-(current[0]-previous[0])*.6)
                camera.Elevation((current[1]-previous[1])*.6)
                camera.OrthogonalizeViewUp()
            self._navigation = (current, pan)
            self.renderer.ResetCameraClippingRange(); self._render_scene()
            event.accept(); return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if self._navigation is not None:
            self._navigation = None; event.accept(); return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        camera = self.renderer.GetActiveCamera()
        steps = event.angleDelta().y()/120.
        camera.SetParallelScale(max(1e-8, camera.GetParallelScale()/(1.18**np.clip(steps,-12,12))))
        self.renderer.ResetCameraClippingRange(); self._render_scene(); event.accept()

    def mouseDoubleClickEvent(self, event):
        picker = vtkPointPicker(); picker.SetTolerance(.01)
        rw, rh = self.GetRenderWindow().GetSize()
        if picker.Pick(event.position().x()*rw/max(1,self.width()), (self.height()-event.position().y())*rh/max(1,self.height()), 0, self.renderer):
            camera = self.renderer.GetActiveCamera(); target = np.array(picker.GetPickPosition())
            shift = target-np.array(camera.GetFocalPoint())
            camera.SetFocalPoint(*target); camera.SetPosition(*(np.array(camera.GetPosition())+shift))
            self.renderer.ResetCameraClippingRange(); self._render_scene()
        event.accept()

    def keyPressEvent(self, event):
        # VTK letter shortcuts can hide points or switch actors to wireframe.
        event.ignore()

    def shutdown(self):
        if not getattr(self, '_finalized', False):
            self.renderer.RemoveAllViewProps()
            self.actors.clear(); self.corner_actors.clear(); self._refs.clear()
            self.GetRenderWindow().GetInteractor().Disable()
            self.Finalize()
            self._finalized = True
