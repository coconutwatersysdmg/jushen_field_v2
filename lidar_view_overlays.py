"""Screen-fixed UI overlays; coordinates stay in their original cloud frame."""
from math import cos, sin, radians

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF


def world_axes_in_cloud(world_yaw_deg):
    """Columns are WORLD +XYZ directions expressed in displayed cloud axes.

    Final segmented clouds already have the truck correction. Translation
    has no effect on directions. Never rotate cloud data here.
    """
    angle = radians(float(world_yaw_deg))
    c, s = cos(angle), sin(angle)
    return np.array(((c, s, 0.), (-s, c, 0.), (0., 0., 1.)))


def project_world_axes(basis, position, focal_point, view_up):
    """Project calibrated world directions with the actual VTK camera basis."""
    forward = np.asarray(focal_point, float)-np.asarray(position, float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.asarray(view_up, float))
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    return np.column_stack((right @ basis, -(up @ basis), (-forward) @ basis))


def overlay_rects(width, height):
    margin = 14.
    diagram_width = min(138., max(116., width*.18), max(90., (height-2*margin)/1.345))
    diagram_height = diagram_width*1.345
    return (QRectF(margin, height-margin-105, 108, 105),
            QRectF(width-margin-diagram_width, height-margin-diagram_height, diagram_width, diagram_height))


def board_kind(result):
    value = result.get('is_high_low_board')
    if value is True or value == 1:
        return 'high_low'
    if value is False or value == 0:
        return 'single'
    mode = result.get('board_mode') or result.get('board_type')
    if mode == 'high_low_board':return 'high_low'
    if mode == 'single_board':return 'single'
    labels = {b.get('board_label') for b in result.get('boards') or []}
    if 'label_3' in labels:return 'high_low'
    return None


def draw_world_axes(painter, rect, projected):
    painter.save()
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.translate(rect.topLeft())
    font = painter.font();font.setPixelSize(11);painter.setFont(font)
    painter.setPen(QColor('#536172'))
    if projected is None:
        painter.drawText(QRectF(8, 28, rect.width()-16, 48), Qt.AlignmentFlag.AlignCenter, '---')
        painter.restore();return
    origin = QPointF(53, 65)
    for index in sorted(range(3), key=lambda i:projected[i,2]):
        dx, dy, depth = projected[index]
        color = QColor(('#cf4b56','#21865f','#377eb7')[index])
        painter.setPen(QPen(color, 2.4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.setBrush(color)
        end = origin+QPointF(dx*28,dy*28)
        if np.hypot(dx,dy)<.14:
            # Face-on axes still show their direction: dot toward / cross away.
            end = origin+QPointF(12 if depth>0 else -12, 12)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawEllipse(end,4,4)
            if depth>0:
                painter.setBrush(color);painter.drawEllipse(end,1.3,1.3)
            else:
                painter.drawLine(end+QPointF(-2,-2),end+QPointF(2,2))
                painter.drawLine(end+QPointF(-2,2),end+QPointF(2,-2))
        else:
            painter.drawLine(origin,end)
            direction=np.array((dx,dy))/np.hypot(dx,dy)
            normal=np.array((-direction[1],direction[0]))
            painter.setBrush(color)
            painter.drawPolygon(QPolygonF([end,
                end-QPointF(*(direction*6+normal*2.5)),
                end-QPointF(*(direction*6-normal*2.5))]))
        label = end+QPointF(dx*10-5,dy*10-7)
        if np.hypot(dx,dy)<.14:label=end+QPointF(5,-7)
        font.setBold(True);painter.setFont(font)
        painter.drawText(QRectF(label.x(),label.y(),17,17),Qt.AlignmentFlag.AlignCenter,'XYZ'[index])
    painter.setPen(Qt.PenStyle.NoPen);painter.setBrush(QColor('#536172'));painter.drawEllipse(origin,2.4,2.4)
    painter.restore()


def draw_board_schematic(painter, rect, kind):
    painter.save();painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.translate(rect.topLeft());painter.scale(rect.width()/174,rect.height()/234)
    font=painter.font();font.setPixelSize(12);painter.setFont(font)
    painter.setPen(QColor('#40566b'))
    font.setBold(False);painter.setFont(font)
    cab=QRectF(49,10,76,29)
    painter.setPen(QPen(QColor('#aab9c7'),1));painter.setBrush(QColor('#e9eef3'));painter.drawRoundedRect(cab,5,5)
    painter.drawLine(QPointF(57,16),QPointF(117,16))
    painter.setPen(QColor('#536172'));painter.drawText(cab,Qt.AlignmentFlag.AlignCenter,'车头')

    def deck(top,bottom,label,start,fill,stroke):
        box=QRectF(46,top,82,bottom-top)
        painter.setPen(QPen(QColor(stroke),1.4));painter.setBrush(QColor(fill));painter.drawRoundedRect(box,2,2)
        painter.setPen(QColor(stroke));painter.drawText(box,Qt.AlignmentFlag.AlignCenter,label)
        for offset,(x,y,left) in enumerate(((46,top,True),(128,top,False),(46,bottom,True),(128,bottom,False))):
            painter.setPen(Qt.PenStyle.NoPen);painter.setBrush(QColor(stroke));painter.drawEllipse(QPointF(x,y),2.5,2.5)
            painter.setPen(QColor('#40566b'))
            painter.drawText(QRectF(7 if left else 133,y-8,34,16),Qt.AlignmentFlag.AlignCenter,f'P{start+offset}')
    if kind=='single':
        deck(54,222,'单板',1,'#e5f3ec','#258466')
    elif kind=='high_low':
        deck(54,94,'高板',1,'#e5f3ec','#258466')
        painter.setPen(QPen(QColor('#abb8c6'),1,Qt.PenStyle.DotLine));painter.drawLine(QPointF(47,103),QPointF(127,103))
        deck(112,222,'低板',5,'#fcf2d9','#a77e2d')
    else:
        painter.setPen(QPen(QColor('#bbc6d1'),1,Qt.PenStyle.DashLine));painter.setBrush(QColor('#f7f9fb'))
        painter.drawRoundedRect(QRectF(46,54,82,168),2,2)
    if kind in ('single','high_low'):
        font.setPixelSize(13);font.setBold(True);painter.setFont(font);painter.setPen(QColor('#526c85'))
        y=138 if kind=='single' else 74
        painter.drawText(QRectF(7,y-9,34,18),Qt.AlignmentFlag.AlignCenter,'E2')
        painter.drawText(QRectF(133,y-9,34,18),Qt.AlignmentFlag.AlignCenter,'E1')
    painter.restore()
