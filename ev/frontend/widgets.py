# -*- coding: utf-8 -*-
# frontend/widgets.py — High-fidelity UI components for FOC Dashboard
from PyQt5 import QtWidgets, QtGui, QtCore
import math
import time

# --- CUSTOM PAINTED TACHOMETER GAUGE (RPM) ---
class RadialGauge(QtWidgets.QWidget):
    def __init__(self, title="RPM", min_val=0, max_val=3000, parent=None):
        super().__init__(parent)
        self.title = title
        self.min_val = min_val
        self.max_val = max_val
        self.current_val = 0
        self.setMinimumSize(180, 180)

    def set_value(self, val):
        self.current_val = val
        self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        
        w, h = self.width(), self.height()
        center = QtCore.QPointF(w / 2.0, h / 2.0 + 5)
        radius = min(w, h) / 2.0 - 15
        
        # 1. Background dark track (subtle modern arc)
        start_angle = 145  # degrees
        span_angle = -290  # degrees
        arc_rect = QtCore.QRectF(center.x() - radius, center.y() - radius, radius*2, radius*2)
        
        p.setPen(QtGui.QPen(QtGui.QColor(20, 20, 30), 8, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
        p.drawArc(arc_rect, start_angle * 16, span_angle * 16)
        
        # 2. Glowing value arc
        pct = (self.current_val - self.min_val) / (self.max_val - self.min_val) if self.max_val > self.min_val else 0
        pct = max(0, min(1, pct))
        val_span = int(span_angle * pct)
        
        if pct > 0.01:
            # Gradient for the sweep
            grad = QtGui.QConicalGradient(center, start_angle)
            grad.setColorAt(0.0, QtGui.QColor("#00e5ff"))   # Cyan
            grad.setColorAt(0.4, QtGui.QColor("#39ff14"))   # Neon Green
            grad.setColorAt(0.8, QtGui.QColor("#ffea00"))   # Yellow
            grad.setColorAt(1.0, QtGui.QColor("#ff3050"))   # Neon Red
            
            # Glow effect (draw multiple slightly thicker transparent arcs)
            glow_pen = QtGui.QPen(QtGui.QBrush(grad), 14)
            glow_pen.setCapStyle(QtCore.Qt.FlatCap)
            for opacity in [30, 60]:
                glow_color = QtGui.QColor(0, 229, 255, opacity)
                p.setPen(QtGui.QPen(glow_color, glow_pen.width() + 6, QtCore.Qt.SolidLine, QtCore.Qt.RoundCap))
                p.drawArc(arc_rect, start_angle * 16, val_span * 16)
            
            # Main solid arc
            main_pen = QtGui.QPen(QtGui.QBrush(grad), 8)
            main_pen.setCapStyle(QtCore.Qt.FlatCap)
            p.setPen(main_pen)
            p.drawArc(arc_rect, start_angle * 16, val_span * 16)
            
        # 3. Clean, modern ticks & numbers (outside the arc)
        tick_radius = radius - 15
        text_radius = radius - 30
        
        for val in range(0, 3100, 100):
            t_pct = val / 3000.0
            angle_deg = start_angle + span_angle * t_pct
            angle_rad = math.radians(angle_deg)
            
            is_major = (val % 500 == 0)
            tick_len = 6 if is_major else 3
            pen_w = 2 if is_major else 1
            col = QtGui.QColor(255, 255, 255, 200) if is_major else QtGui.QColor(100, 100, 120, 100)
            
            p.setPen(QtGui.QPen(col, pen_w))
            
            dx = math.cos(angle_rad)
            dy = -math.sin(angle_rad)
            
            p1 = QtCore.QPointF(center.x() + tick_radius * dx, center.y() + tick_radius * dy)
            p2 = QtCore.QPointF(center.x() + (tick_radius - tick_len) * dx, center.y() + (tick_radius - tick_len) * dy)
            p.drawLine(p1, p2)
            
            if is_major:
                label_val = val // 100
                p.setPen(QtGui.QColor(150, 150, 170))
                p.setFont(QtGui.QFont("Segoe UI", 8, QtGui.QFont.Bold))
                tx = center.x() + text_radius * dx
                ty = center.y() + text_radius * dy
                text_rect = QtCore.QRectF(tx - 15, ty - 10, 30, 20)
                p.drawText(text_rect, QtCore.Qt.AlignCenter, str(label_val))
                
        # 4. Sleek Needle (polygon)
        if pct >= 0:
            needle_angle_deg = start_angle + span_angle * pct
            needle_angle_rad = math.radians(needle_angle_deg)
            ndx = math.cos(needle_angle_rad)
            ndy = -math.sin(needle_angle_rad)
            
            # Perpendicular vector for needle width
            px = math.cos(needle_angle_rad + math.pi/2)
            py = -math.sin(needle_angle_rad + math.pi/2)
            
            needle_len = radius - 10
            base_width = 4
            
            tip = QtCore.QPointF(center.x() + needle_len * ndx, center.y() + needle_len * ndy)
            left_base = QtCore.QPointF(center.x() + base_width * px, center.y() + base_width * py)
            right_base = QtCore.QPointF(center.x() - base_width * px, center.y() - base_width * py)
            tail = QtCore.QPointF(center.x() - 10 * ndx, center.y() - 10 * ndy)
            
            needle_poly = QtGui.QPolygonF([tip, left_base, tail, right_base])
            
            # Draw glow under needle
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor(255, 48, 80, 100))
            p.drawPolygon(needle_poly)
            
            # Draw needle core
            p.setBrush(QtGui.QColor(255, 48, 80))
            p.drawPolygon(needle_poly)
            
        # 5. Modern pivot cap
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(15, 15, 20))
        p.drawEllipse(center, 12, 12)
        
        p.setBrush(QtGui.QColor(255, 48, 80))
        p.drawEllipse(center, 4, 4)


# --- PREMIUM POWER DIAGNOSTICS PANEL ---
class PowerMeterPanel(QtWidgets.QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setStyleSheet("""
            QFrame { 
                background: #11111e; 
                border-radius: 8px; 
                border: 1px solid #2a2a3e; 
            }
            QLabel { 
                font-family: 'Segoe UI'; 
                color: #DDD; 
            }
        """)
        self.setMinimumHeight(200)
        self.setMaximumHeight(320)
        
        layout = QtWidgets.QVBoxLayout(self)
        layout.setSpacing(6)
        layout.setContentsMargins(10, 8, 10, 8)
        
        # Header
        lbl = QtWidgets.QLabel("DIAGNOSTICS & POWER")
        lbl.setStyleSheet("font-weight: bold; color: #8888b0; font-size: 10px; letter-spacing: 1px;")
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(lbl)
        
        # Grid layout
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(6)
        
        # Columns Headers
        h_cons = QtWidgets.QLabel("TIÊU THỤ (MOTOR)")
        h_cons.setStyleSheet("color: #00e5ff; font-size: 8px; font-weight: bold; letter-spacing: 0.5px;")
        h_cons.setAlignment(QtCore.Qt.AlignCenter)
        h_regen = QtWidgets.QLabel("TÁI SINH (GENERATOR)")
        h_regen.setStyleSheet("color: #39ff14; font-size: 8px; font-weight: bold; letter-spacing: 0.5px;")
        h_regen.setAlignment(QtCore.Qt.AlignCenter)
        grid.addWidget(h_cons, 0, 0)
        grid.addWidget(h_regen, 0, 1)
        
        def make_card(val_color, suffix):
            f = QtWidgets.QFrame()
            f.setStyleSheet("background: #09090f; border-radius: 4px; border: 1px solid #1a1a2b;")
            fl = QtWidgets.QVBoxLayout(f)
            fl.setContentsMargins(4, 4, 4, 4)
            fl.setSpacing(0)
            
            val = QtWidgets.QLabel("0.0")
            val.setStyleSheet(f"color: {val_color}; font-size: 16px; font-weight: bold; font-family: 'Consolas', 'Monospace';")
            val.setAlignment(QtCore.Qt.AlignCenter)
            
            sfx = QtWidgets.QLabel(suffix)
            sfx.setStyleSheet("color: #555577; font-size: 8px; font-weight: bold;")
            sfx.setAlignment(QtCore.Qt.AlignCenter)
            
            fl.addWidget(val)
            fl.addWidget(sfx)
            return f, val
            
        # Power, Volt, Amp cards
        self.f_cu, self.lbl_cons_u = make_card("#00e5ff", "VOLTAGE (V)")
        self.f_ru, self.lbl_regen_u = make_card("#39ff14", "BEMF PEAK (V)")
        self.f_ci, self.lbl_cons_i = make_card("#ff007f", "CURRENT (A)")
        self.f_ri, self.lbl_regen_i = make_card("#39ff14", "REGEN CURRENT (A)")
        self.f_cp, self.lbl_cons_p = make_card("#ffea00", "POWER (W)")
        self.f_rp, self.lbl_regen_p = make_card("#39ff14", "REGEN POWER (W)")
        
        grid.addWidget(self.f_cu, 1, 0)
        grid.addWidget(self.f_ru, 1, 1)
        grid.addWidget(self.f_ci, 2, 0)
        grid.addWidget(self.f_ri, 2, 1)
        grid.addWidget(self.f_cp, 3, 0)
        grid.addWidget(self.f_rp, 3, 1)
        
        layout.addLayout(grid)
        
        # Bottom frequency panel
        self.lbl_freq = QtWidgets.QLabel("TẦN SỐ ĐIỆN: 0.0 Hz")
        self.lbl_freq.setStyleSheet("color: #8888b0; font-size: 9px; font-weight: bold; border-top: 1px solid #1a1a2b; padding-top: 4px; margin-top: 2px;")
        self.lbl_freq.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(self.lbl_freq)

    def update_vals(self, u_cons, i_cons, u_regen, i_regen, freq):
        p_cons = u_cons * i_cons
        self.lbl_cons_u.setText(f"{u_cons:.1f}")
        self.lbl_cons_i.setText(f"{i_cons:.1f}")
        self.lbl_cons_p.setText(f"{p_cons:.0f}")
        
        p_regen = u_regen * i_regen
        self.lbl_regen_u.setText(f"{u_regen:.1f}")
        self.lbl_regen_i.setText(f"{i_regen:.1f}")
        self.lbl_regen_p.setText(f"{p_regen:.0f}")
        
        self.lbl_freq.setText(f"TẦN SỐ ĐIỆN: {freq:.1f} Hz")


# --- PREMIUM H-BRIDGE MOSFET VISUALIZER WITH FLOW ANIMATION ---
class MosfetStatusWidget(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(200)
        self.states = [0.0]*6 
        self.setStyleSheet("background: #0f0f18;")
        
        # High speed animation buffer
        self.val_buffer = []
        self.anim_timer = QtCore.QTimer(self)
        self.anim_timer.timeout.connect(self._anim_tick)
        self.anim_timer.start(5)  # 5ms = 200 FPS
        
    def feed_data(self, pas, pbs, pcs):
        if not pas or not pbs or not pcs:
            return
            
        # Prevent infinite growth if UI lags
        if len(self.val_buffer) > 100:
            self.val_buffer = self.val_buffer[-50:]
            
        for a, b, c in zip(pas, pbs, pcs):
            self.val_buffer.append((a / 1000.0, b / 1000.0, c / 1000.0))

    def _anim_tick(self):
        if not self.val_buffer:
            return
            
        # Consume faster if buffer is getting full
        consume = 1
        if len(self.val_buffer) > 30:
            consume = 2
        if len(self.val_buffer) > 60:
            consume = 5
            
        va, vb, vc = 0, 0, 0
        for _ in range(consume):
            if not self.val_buffer: break
            va, vb, vc = self.val_buffer.pop(0)
            
        th = 0.1
        new_states = [0.0]*6
        vals = [va, vb, vc]
        
        # Phase U
        if vals[0] > th: new_states[0] = 1.0
        elif vals[0] < -th: new_states[1] = 1.0
        
        # Phase V
        if vals[1] > th: new_states[2] = 1.0
        elif vals[1] < -th: new_states[3] = 1.0
        
        # Phase W
        if vals[2] > th: new_states[4] = 1.0
        elif vals[2] < -th: new_states[5] = 1.0
        
        if self.states != new_states:
            self.states = new_states
            self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        
        w, h = self.width(), self.height()
        
        # Glassmorphic outer frame background
        p.fillRect(self.rect(), QtGui.QColor(15, 15, 24))
        
        # Grid lines (dark blueish tech lines)
        p.setPen(QtGui.QPen(QtGui.QColor(24, 24, 38), 1))
        step = 25
        for x in range(0, w, step): p.drawLine(x, 0, x, h)
        for y in range(0, h, step): p.drawLine(0, y, w, y)
        
        # Bus Lines geometry
        margin_x = 40
        margin_y = 35
        bus_top_y = margin_y
        bus_bot_y = h - margin_y
        
        # VBUS Line (Glowing Red)
        p.setPen(QtGui.QPen(QtGui.QColor(255, 30, 80, 200), 3))
        p.drawLine(margin_x, bus_top_y, w - margin_x, bus_top_y)
        p.setFont(QtGui.QFont("Segoe UI", 8, QtGui.QFont.Bold))
        p.setPen(QtGui.QColor(255, 30, 80))
        p.drawText(w - margin_x + 8, bus_top_y + 4, "VBUS")

        # GND Line (Glowing Cyan-grey)
        p.setPen(QtGui.QPen(QtGui.QColor(30, 150, 255, 200), 3))
        p.drawLine(margin_x, bus_bot_y, w - margin_x, bus_bot_y)
        p.setPen(QtGui.QColor(30, 150, 255))
        p.drawText(w - margin_x + 8, bus_bot_y + 4, "GND")

        # Layout parameters for 3 phases
        leg_spacing = (w - 2 * margin_x) // 3
        colors = ["#ff3366", "#33ffaa", "#ffaa33"]  # Red-Pink, Emerald, Orange
        phase_labels = ["U", "V", "W"]
        q_top_list = ["Q1", "Q3", "Q5"] # High-sides
        q_bot_list = ["Q2", "Q4", "Q6"] # Low-sides
        
        # Render H-Bridge Legs
        for i in range(3):
            cx = margin_x + i * leg_spacing + leg_spacing // 2
            col = QtGui.QColor(colors[i])
            
            # Phase leg center lines
            p.setPen(QtGui.QPen(QtGui.QColor(40, 40, 60), 2))
            p.drawLine(cx, bus_top_y, cx, bus_bot_y)
            
            # Render Top MOSFET
            self.draw_schematic_fet(p, cx, bus_top_y + 35, col, self.states[i*2], q_top_list[i], True)
            
            # Render Bottom MOSFET
            self.draw_schematic_fet(p, cx, bus_bot_y - 35, col, self.states[i*2+1], q_bot_list[i], False)
            
            # Output node
            mid_y = h // 2
            p.setBrush(QtGui.QBrush(col))
            p.setPen(QtCore.Qt.NoPen)
            p.drawEllipse(QtCore.QPoint(cx, mid_y), 5, 5)
            
            p.setPen(col)
            p.setFont(QtGui.QFont("Segoe UI", 9, QtGui.QFont.Bold))
            p.drawText(cx + 15, mid_y + 5, f"{phase_labels[i]}")

        # --- ANIMATED MARCHING ANTS CURRENT FLOW VISUALIZATION ---
        s_a = 1 if self.states[0] > 0.5 else 0
        s_b = 1 if self.states[2] > 0.5 else 0
        s_c = 1 if self.states[4] > 0.5 else 0
        val = (s_a << 2) | (s_b << 1) | s_c
        
        cx_u = margin_x + 0 * leg_spacing + leg_spacing // 2
        cx_v = margin_x + 1 * leg_spacing + leg_spacing // 2
        cx_w = margin_x + 2 * leg_spacing + leg_spacing // 2
        mid_y = h // 2
        
        flow_path = None
        flow_col = "#39ff14"  # Default neon green
        
        # Check active Step and map current flow path:
        if val == 5:  # Step 1: U -> V (Q1 top U, Q4 bot V ON)
            flow_path = [
                QtCore.QPoint(cx_u, bus_top_y),
                QtCore.QPoint(cx_u, mid_y),
                QtCore.QPoint(cx_v, mid_y),
                QtCore.QPoint(cx_v, bus_bot_y)
            ]
            step_text = "STEP 1: U -> V (Q1 & Q4 ON)"
        elif val == 4:  # Step 2: U -> W (Q1 top U, Q6 bot W ON)
            flow_path = [
                QtCore.QPoint(cx_u, bus_top_y),
                QtCore.QPoint(cx_u, mid_y),
                QtCore.QPoint(cx_w, mid_y),
                QtCore.QPoint(cx_w, bus_bot_y)
            ]
            step_text = "STEP 2: U -> W (Q1 & Q6 ON)"
        elif val == 6:  # Step 3: V -> W (Q3 top V, Q6 bot W ON)
            flow_path = [
                QtCore.QPoint(cx_v, bus_top_y),
                QtCore.QPoint(cx_v, mid_y),
                QtCore.QPoint(cx_w, mid_y),
                QtCore.QPoint(cx_w, bus_bot_y)
            ]
            step_text = "STEP 3: V -> W (Q3 & Q6 ON)"
        elif val == 2:  # Step 4: V -> U (Q3 top V, Q2 bot U ON)
            flow_path = [
                QtCore.QPoint(cx_v, bus_top_y),
                QtCore.QPoint(cx_v, mid_y),
                QtCore.QPoint(cx_u, mid_y),
                QtCore.QPoint(cx_u, bus_bot_y)
            ]
            step_text = "STEP 4: V -> U (Q3 & Q2 ON)"
        elif val == 3:  # Step 5: W -> U (Q5 top W, Q2 bot U ON)
            flow_path = [
                QtCore.QPoint(cx_w, bus_top_y),
                QtCore.QPoint(cx_w, mid_y),
                QtCore.QPoint(cx_u, mid_y),
                QtCore.QPoint(cx_u, bus_bot_y)
            ]
            step_text = "STEP 5: W -> U (Q5 & Q2 ON)"
        elif val == 1:  # Step 6: W -> V (Q5 top W, Q4 bot V ON)
            flow_path = [
                QtCore.QPoint(cx_w, bus_top_y),
                QtCore.QPoint(cx_w, mid_y),
                QtCore.QPoint(cx_v, mid_y),
                QtCore.QPoint(cx_v, bus_bot_y)
            ]
            step_text = "STEP 6: W -> V (Q5 & Q4 ON)"
        else:
            step_text = "INVERTER OFF (FREELOCK)"
            flow_col = "#ff2a2a"

        # Draw the animated flow
        if flow_path:
            p.save()
            # Marching ants dashed pen
            pen = QtGui.QPen(QtGui.QColor(flow_col), 3, QtCore.Qt.DashLine)
            offset = int(time.time() * 25) % 40
            pen.setDashPattern([8, 6])
            pen.setDashOffset(-offset)
            p.setPen(pen)
            p.setBrush(QtCore.Qt.NoBrush)
            
            path = QtGui.QPainterPath()
            path.moveTo(flow_path[0])
            for pt in flow_path[1:]:
                path.lineTo(pt)
            p.drawPath(path)
            p.restore()
            
            # Glow aura for step text
            p.setFont(QtGui.QFont("Segoe UI", 10, QtGui.QFont.Bold))
            p.setPen(QtGui.QColor(57, 255, 20, 230))
            p.drawText(15, 22, step_text)
        else:
            p.setFont(QtGui.QFont("Segoe UI", 9, QtGui.QFont.Bold))
            p.setPen(QtGui.QColor(150, 150, 170))
            p.drawText(15, 22, step_text)

    def draw_schematic_fet(self, p, x, y, color, duty, label, is_top):
        r = 18
        # Lead lines
        p.setPen(QtGui.QPen(QtGui.QColor(70, 70, 90), 2))
        if is_top: p.drawLine(x, y - r, x, y - r - 10)
        else:      p.drawLine(x, y + r, x, y + r + 10)
            
        rect = QtCore.QRect(x - r, y - r, 2*r, 2*r)
        
        # Base body circle
        p.setBrush(QtGui.QBrush(QtGui.QColor(15, 15, 24)))
        p.setPen(QtGui.QPen(QtGui.QColor(60, 60, 80), 1.5))
        p.drawEllipse(rect)
        
        # If gate is active, paint neon radial gradient
        if duty > 0.05:
            p.save()
            grad = QtGui.QRadialGradient(x, y, r)
            grad.setColorAt(0, color)
            grad.setColorAt(1, color.darker(200))
            p.setBrush(QtGui.QBrush(grad))
            p.setPen(QtGui.QPen(QtCore.Qt.white, 1.5))
            
            visual_opacity = 0.3 + (0.7 * duty)
            p.setOpacity(visual_opacity) 
            p.drawEllipse(rect)
            
            # Glow ring
            p.setBrush(QtCore.Qt.NoBrush)
            p.setPen(QtGui.QPen(color, 4))
            p.setOpacity(visual_opacity * 0.7)
            p.drawEllipse(rect.adjusted(-1,-1,1,1))
            p.restore()
        
        # Label inside Q1-Q6
        is_lit = (duty > 0.5)
        p.setPen(QtGui.QColor("#FFFFFF") if is_lit else QtGui.QColor("#8888aa"))
        p.setFont(QtGui.QFont("Consolas", 8, QtGui.QFont.Bold))
        p.drawText(rect, QtCore.Qt.AlignCenter, label)
        
        # Gate trigger line

# --- DRIVER DASHBOARD WIDGET ---
class DriverDashboardWidget(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background: #050508; color: white;")
        layout = QtWidgets.QHBoxLayout(self)
        
        # Left Panel (Power, Volt, Amp)
        left_layout = QtWidgets.QVBoxLayout()
        self.lbl_power = QtWidgets.QLabel("0 W")
        self.lbl_power.setStyleSheet("font-size: 40px; font-weight: bold; color: #ffea00; font-family: 'Consolas';")
        self.lbl_power.setAlignment(QtCore.Qt.AlignCenter)
        lbl_power_desc = QtWidgets.QLabel("POWER")
        lbl_power_desc.setStyleSheet("font-size: 14px; color: #8888aa;")
        lbl_power_desc.setAlignment(QtCore.Qt.AlignCenter)
        
        self.lbl_voltage = QtWidgets.QLabel("0.0 V")
        self.lbl_voltage.setStyleSheet("font-size: 30px; font-weight: bold; color: #00e5ff; font-family: 'Consolas';")
        self.lbl_voltage.setAlignment(QtCore.Qt.AlignCenter)
        lbl_voltage_desc = QtWidgets.QLabel("VOLTAGE")
        lbl_voltage_desc.setStyleSheet("font-size: 14px; color: #8888aa;")
        lbl_voltage_desc.setAlignment(QtCore.Qt.AlignCenter)
        
        self.lbl_current = QtWidgets.QLabel("0.0 A")
        self.lbl_current.setStyleSheet("font-size: 30px; font-weight: bold; color: #ff007f; font-family: 'Consolas';")
        self.lbl_current.setAlignment(QtCore.Qt.AlignCenter)
        lbl_current_desc = QtWidgets.QLabel("CURRENT")
        lbl_current_desc.setStyleSheet("font-size: 14px; color: #8888aa;")
        lbl_current_desc.setAlignment(QtCore.Qt.AlignCenter)
        
        left_layout.addStretch()
        left_layout.addWidget(self.lbl_power)
        left_layout.addWidget(lbl_power_desc)
        left_layout.addSpacing(30)
        left_layout.addWidget(self.lbl_voltage)
        left_layout.addWidget(lbl_voltage_desc)
        left_layout.addSpacing(30)
        left_layout.addWidget(self.lbl_current)
        left_layout.addWidget(lbl_current_desc)
        left_layout.addStretch()
        
        # Center Panel (Tachometer)
        center_layout = QtWidgets.QVBoxLayout()
        self.gauge = RadialGauge(title="RPM", min_val=0, max_val=3000)
        center_layout.addStretch()
        center_layout.addWidget(self.gauge)
        center_layout.addStretch()
        
        # Right Panel (Gear and Mode)
        right_layout = QtWidgets.QVBoxLayout()
        self.lbl_gear = QtWidgets.QLabel("N")
        self.lbl_gear.setStyleSheet("font-size: 80px; font-weight: bold; color: #ffaa33;")
        self.lbl_gear.setAlignment(QtCore.Qt.AlignCenter)
        lbl_gear_desc = QtWidgets.QLabel("GEAR")
        lbl_gear_desc.setStyleSheet("font-size: 14px; color: #8888aa;")
        lbl_gear_desc.setAlignment(QtCore.Qt.AlignCenter)
        
        self.lbl_mode = QtWidgets.QLabel("NORMAL")
        self.lbl_mode.setStyleSheet("font-size: 30px; font-weight: bold; color: #00e5ff;")
        self.lbl_mode.setAlignment(QtCore.Qt.AlignCenter)
        lbl_mode_desc = QtWidgets.QLabel("DRIVE MODE")
        lbl_mode_desc.setStyleSheet("font-size: 14px; color: #8888aa;")
        lbl_mode_desc.setAlignment(QtCore.Qt.AlignCenter)
        
        right_layout.addStretch()
        right_layout.addWidget(self.lbl_gear)
        right_layout.addWidget(lbl_gear_desc)
        right_layout.addSpacing(50)
        right_layout.addWidget(self.lbl_mode)
        right_layout.addWidget(lbl_mode_desc)
        right_layout.addStretch()
        
        layout.addLayout(left_layout, 1)
        layout.addLayout(center_layout, 2)
        layout.addLayout(right_layout, 1)

    def update_data(self, rpm, power, voltage, current, gear, mode):
        self.gauge.set_value(rpm)
        self.lbl_power.setText(f"{power:.0f} W")
        self.lbl_voltage.setText(f"{voltage:.1f} V")
        self.lbl_current.setText(f"{current:.1f} A")
        
        self.lbl_gear.setText(gear)
        if gear == "R":
            self.lbl_gear.setStyleSheet("font-size: 80px; font-weight: bold; color: #ff3050;")
        elif gear == "N":
            self.lbl_gear.setStyleSheet("font-size: 80px; font-weight: bold; color: #ffaa33;")
        else:
            self.lbl_gear.setStyleSheet("font-size: 80px; font-weight: bold; color: #39ff14;")
            
        self.lbl_mode.setText(mode)
        if mode == "ECO":
            self.lbl_mode.setStyleSheet("font-size: 30px; font-weight: bold; color: #39ff14;")
        elif mode == "SPORT":
            self.lbl_mode.setStyleSheet("font-size: 30px; font-weight: bold; color: #c850ff;")
        else:
            self.lbl_mode.setStyleSheet("font-size: 30px; font-weight: bold; color: #00e5ff;")

# --- SETTINGS WIDGET ---
class SettingsWidget(QtWidgets.QWidget):
    setting_changed = QtCore.pyqtSignal(str, object)
    
    # View flags (which graphs are shown)
    VIEW_PWM       = 0  # PWM Sine (Phase voltages)
    VIEW_ENCODER   = 1  # Encoder Angle & Sync
    VIEW_CURRENT   = 2  # Ia, Ib, Ic
    VIEW_ALPHABETA = 3  # Iα, Iβ (Clarke)
    VIEW_PARK      = 4  # Id, Iq (Park)
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background: #06060e; color: white;")
        
        # ── State ────────────────────────────────────────────────────────
        # View checkboxes: which views are enabled (multi-select)
        self.view_flags = [True, False, False, False, False]   # default: only PWM Sine
        
        # Parameter values
        self.params = [
            {"key": "MaxI",       "label": "Dòng tổng tối đa","val": 255.0,  "step": 0.5,   "min": 1.0,  "max": 255.0, "fmt": "{:.1f} A"},
            {"key": "V_Xa",       "label": "Tái sinh max", "val": 24.0, "step": 0.5,   "min": 15.0, "max": 24.0, "fmt": "{:.1f} V"},
            {"key": "V_RegenEn",  "label": "Min mở tái sinh", "val": 14.0, "step": 0.5, "min": 14.0, "max": 40.0, "fmt": "{:.1f} V"},
            {"key": "CalibEncoder", "label": "[ Dò Góc Encoder ]", "val": 0, "step": 0, "min": 0, "max": 0, "fmt": " GIỮ 2S ĐỂ DÒ "},

        {"key": "PolePairs", "label": "[ Số Cặp Cực (Pole) ]", "val": 5, "step": 1, "min": 1, "max": 30, "fmt": "{:.0f}"},
        {"key": "Kp_speed", "label": "[ Kp (Vận Tốc) ]", "val": 0.005, "step": 0.001, "min": 0.001, "max": 0.100, "fmt": "{:.3f}"},
        {"key": "Ki_speed", "label": "[ Ki (Vận Tốc) ]", "val": 0.000005, "step": 0.000001, "min": 0.000001, "max": 0.000050, "fmt": "{:.6f}"},
        {"key": "RPM_max_eco", "label": "[ Tốc Độ Max (ECO) ]", "val": 600, "step": 50, "min": 100, "max": 5000, "fmt": "{:.0f} RPM"},
        {"key": "RPM_max_normal", "label": "[ Tốc Độ Max (NORMAL) ]", "val": 1200, "step": 50, "min": 100, "max": 5000, "fmt": "{:.0f} RPM"},
        {"key": "RPM_max_sport", "label": "[ Tốc Độ Max (SPORT) ]", "val": 1800, "step": 50, "min": 100, "max": 5000, "fmt": "{:.0f} RPM"},
        ]
        
        # Load from JSON
        self.config_path = "ev_settings.json"
        import os, json
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r") as f:
                    saved = json.load(f)
                    for p in self.params:
                        if p["key"] in saved:
                            val = float(saved[p["key"]])
                            p["val"] = max(p["min"], min(p["max"], val))
            except Exception as e:
                print("Error loading settings:", e)
        
        # Navigation
        self.view_idx = 0   # which view checkbox is highlighted (EC1)
        self.param_idx = 0  # which param row is highlighted (EC2)
        self.editing_param = False # is EC2 currently adjusting a value?
        
        # ── Root layout ───────────────────────────────────────────────────
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        
        # Header bar — telemetry style
        header = QtWidgets.QFrame()
        header.setFixedHeight(28)
        header.setStyleSheet("background:#0a0a0a; border-bottom: 1px solid #222222;")
        hlay = QtWidgets.QHBoxLayout(header)
        hlay.setContentsMargins(12, 0, 12, 0)
        
        title = QtWidgets.QLabel("CÀI ĐẶT")
        title.setStyleSheet("font-size: 10px; font-weight: bold; color: #888888; letter-spacing: 4px; font-family:'Consolas';")
        hlay.addWidget(title)
        
        hlay.addStretch()
        
        copyright_lbl = QtWidgets.QLabel("© 2026 Vũ Trường Thi")
        copyright_lbl.setStyleSheet("font-size: 10px; font-weight: bold; color: #00e5ff; font-family:'Consolas'; letter-spacing: 2px;")
        hlay.addWidget(copyright_lbl)
        
        hlay.addStretch()
        
        hint = QtWidgets.QLabel("EC1 cuộn  ·  EC1 nhấn = chọn  ·  Giữ 2 nút 3s → Lưu & Thoát")
        hint.setStyleSheet("font-size: 8px; color: #444444; font-family:'Consolas';")
        hlay.addWidget(hint)
        root.addWidget(header)
        
        # ── Body (Two columns + Bottom debug) ───────────────────────────────
        main_body = QtWidgets.QVBoxLayout()
        main_body.setContentsMargins(0, 0, 0, 0)
        main_body.setSpacing(0)
        root.addLayout(main_body, 1)
        
        body = QtWidgets.QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        main_body.addLayout(body, 2)
        
        # ── LEFT PANEL — VIEW (telemetry style) ─────────────────────────────
        self.left_panel = QtWidgets.QFrame()
        self.left_panel.setStyleSheet("QFrame { background: #080808; border-right: 1px solid #1e1e1e; }")
        left = QtWidgets.QVBoxLayout(self.left_panel)
        left.setContentsMargins(14, 14, 14, 14)
        left.setSpacing(2)
        
        view_title = QtWidgets.QLabel("BIỂU ĐỒ HIỂN THỊ")
        view_title.setStyleSheet("font-size: 11px; font-weight: bold; color: #555555; letter-spacing: 4px; font-family:'Consolas'; margin-bottom:6px;")
        left.addWidget(view_title)
        
        sep1 = QtWidgets.QFrame()
        sep1.setFixedHeight(1)
        sep1.setStyleSheet("background: #1e1e1e;")
        left.addWidget(sep1)
        left.addSpacing(6)
        
        self.view_items = [
            ("PWM Sine",  "Điện áp Pha  Vu Vv Vw",      "#e6c800"),
            ("Encoder",   "Góc quay & Đồng bộ",         "#00cccc"),
            ("Current",   "Dòng điện Pha  Iu Iv Iw (Sắp có)",    "#444444"),
            ("Clarke",    "Hệ tọa độ tĩnh  Iα Iβ (Sắp có)", "#444444"),
            ("Park",      "Hệ tọa độ xoay FOC  Id Iq (Sắp có)",  "#444444"),
        ]
        self.view_rows = []
        self.view_check_icons = []
        
        for i, (name, sub, color) in enumerate(self.view_items):
            row = QtWidgets.QFrame()
            row.setFixedHeight(38)
            row.setStyleSheet("border-radius: 2px; margin-bottom: 3px;")
            row_lay = QtWidgets.QHBoxLayout(row)
            row_lay.setContentsMargins(8, 0, 8, 0)
            row_lay.setSpacing(10)
            
            # Checkbox indicator
            chk = QtWidgets.QLabel()
            chk.setFixedSize(14, 14)
            chk.setAlignment(QtCore.Qt.AlignCenter)
            row_lay.addWidget(chk)
            
            # Colored name + sub label
            lbl_name = QtWidgets.QLabel(name)
            lbl_name.setStyleSheet(f"font-size: 12px; font-weight: bold; color: {color}; font-family:'Consolas';")
            row_lay.addWidget(lbl_name)
            
            lbl_sub = QtWidgets.QLabel(sub)
            lbl_sub.setStyleSheet("font-size: 10px; color: #666666; font-family:'Consolas';")
            row_lay.addWidget(lbl_sub)
            row_lay.addStretch()
            
            self.view_rows.append(row)
            self.view_check_icons.append(chk)
            left.addWidget(row)
            
        left.addStretch()
        body.addWidget(self.left_panel, 1)
        
        # ── RIGHT PANEL — PARAMETERS (telemetry style) ─────────────────────
        self.right_panel = QtWidgets.QFrame()
        self.right_panel.setStyleSheet("QFrame { background: #060606; border-left: 1px solid #1a1a1a; }")
        right = QtWidgets.QVBoxLayout(self.right_panel)
        right.setContentsMargins(14, 14, 14, 14)
        right.setSpacing(2)
        
        param_title = QtWidgets.QLabel("THÔNG SỐ ĐỘNG CƠ")
        param_title.setStyleSheet("font-size: 11px; font-weight: bold; color: #555555; letter-spacing: 4px; font-family:'Consolas'; margin-bottom:6px;")
        right.addWidget(param_title)
        
        sep2 = QtWidgets.QFrame()
        sep2.setFixedHeight(1)
        sep2.setStyleSheet("background: #1e1e1e;")
        right.addWidget(sep2)
        right.addSpacing(6)
        
        self.param_rows = []
        self.param_val_labels = []
        self.param_bar_fills = []
        
        for i, p in enumerate(self.params):
            row = QtWidgets.QFrame()
            row.setFixedHeight(46)
            row.setStyleSheet("border-radius: 2px; margin-bottom: 3px;")
            row_lay = QtWidgets.QVBoxLayout(row)
            row_lay.setContentsMargins(10, 6, 10, 6)
            row_lay.setSpacing(3)
            
            # Top: label + value
            top = QtWidgets.QHBoxLayout()
            lbl = QtWidgets.QLabel(p["label"])
            lbl.setStyleSheet("font-size: 12px; font-weight: bold; color: #a0a0a0; font-family:'Consolas';")
            val = QtWidgets.QLabel(p["fmt"].format(p["val"]))
            val.setStyleSheet("font-size: 16px; font-weight: bold; color: #cccccc; font-family:'Consolas';")
            val.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            top.addWidget(lbl)
            top.addStretch()
            top.addWidget(val)
            row_lay.addLayout(top)
            
            # Thin progress bar
            track = QtWidgets.QFrame()
            track.setFixedHeight(2)
            track.setStyleSheet("background: #1a1a1a; border-radius: 1px;")
            track_lay = QtWidgets.QHBoxLayout(track)
            track_lay.setContentsMargins(0, 0, 0, 0)
            track_lay.setSpacing(0)
            fill = QtWidgets.QFrame()
            fill.setFixedHeight(2)
            pct = (p["val"] - p["min"]) / max(p["max"] - p["min"], 1e-9)
            fill.setStyleSheet("background: #336699; border-radius: 1px;")
            track_lay.addWidget(fill, int(pct * 100))
            track_lay.addStretch(100 - int(pct * 100))
            row_lay.addWidget(track)
            
            self.param_rows.append(row)
            self.param_val_labels.append(val)
            self.param_bar_fills.append((fill, track_lay, p))
            right.addWidget(row)
            
        right.addStretch()
        body.addWidget(self.right_panel, 1)
        
        # ── BOTTOM PANEL — DEBUG & FAULTS ─────────────────────────────────
        self.debug_panel = QtWidgets.QFrame()
        self.debug_panel.setStyleSheet("QFrame { background: #04040a; border-top: 1px solid #1a1a1a; }")
        dbg_lay = QtWidgets.QHBoxLayout(self.debug_panel)
        dbg_lay.setContentsMargins(14, 8, 14, 8)
        dbg_lay.setSpacing(20)
        
        # TX/RX Text Edits
        txt_lay = QtWidgets.QVBoxLayout()
        txt_lay.setSpacing(4)
        
        lbl_tx = QtWidgets.QLabel("UART TX (Pi4 -> STM32):")
        lbl_tx.setStyleSheet("font-size: 9px; font-weight: bold; color: #555555; font-family:'Consolas';")
        self.txt_tx = QtWidgets.QLabel("-")
        self.txt_tx.setStyleSheet("font-size: 11px; color: #00e5ff; font-family:'Consolas'; background: #000; border: 1px solid #222; padding: 2px;")
        
        lbl_rx = QtWidgets.QLabel("UART RX (STM32 -> Pi4):")
        lbl_rx.setStyleSheet("font-size: 9px; font-weight: bold; color: #555555; font-family:'Consolas';")
        self.txt_rx = QtWidgets.QLabel("-")
        self.txt_rx.setStyleSheet("font-size: 11px; color: #39ff14; font-family:'Consolas'; background: #000; border: 1px solid #222; padding: 2px;")
        
        lbl_enc = QtWidgets.QLabel("ENCODER RAW (0-32767):")
        lbl_enc.setStyleSheet("font-size: 9px; font-weight: bold; color: #555555; font-family:'Consolas';")
        self.lbl_enc_val = QtWidgets.QLabel("0")
        self.lbl_enc_val.setStyleSheet("font-size: 14px; font-weight: bold; color: #ffaa00; font-family:'Consolas'; background: #000; border: 1px solid #222; padding: 2px;")
        
        txt_lay.addWidget(lbl_tx)
        txt_lay.addWidget(self.txt_tx)
        txt_lay.addWidget(lbl_rx)
        txt_lay.addWidget(self.txt_rx)
        txt_lay.addWidget(lbl_enc)
        txt_lay.addWidget(self.lbl_enc_val)
        dbg_lay.addLayout(txt_lay, 2)
        
        # Fault Indicators
        fault_lay = QtWidgets.QVBoxLayout()
        fault_lay.setSpacing(6)
        
        self.ind_oc = QtWidgets.QLabel("OVERCURRENT FAULT")
        self.ind_oc.setAlignment(QtCore.Qt.AlignCenter)
        self.ind_oc.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
        
        self.ind_pl = QtWidgets.QLabel("PHASE LOSS FAULT")
        self.ind_pl.setAlignment(QtCore.Qt.AlignCenter)
        self.ind_pl.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
        
        self.ind_enc = QtWidgets.QLabel("ENCODER FAULT")
        self.ind_enc.setAlignment(QtCore.Qt.AlignCenter)
        self.ind_enc.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
        
        self.ind_sl = QtWidgets.QLabel("SOFT LIMIT ACTIVE")
        self.ind_sl.setAlignment(QtCore.Qt.AlignCenter)
        self.ind_sl.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
        
        fault_lay.addWidget(self.ind_oc)
        fault_lay.addWidget(self.ind_pl)
        fault_lay.addWidget(self.ind_enc)
        fault_lay.addWidget(self.ind_sl)
        dbg_lay.addLayout(fault_lay, 1)
        
        main_body.addWidget(self.debug_panel, 1)
        
        # ── Initial render ─────────────────────────────────────────────────
        self._update_highlight()

    # ── Rendering helpers ─────────────────────────────────────────────────
    def _update_highlight(self):
        # Left panel (always active for EC1)
        self.left_panel.setStyleSheet("QFrame { background: #080808; border-right: 1px solid #1e1e1e; border-top: 1px solid #336699; }")
        
        # Right panel (always active for EC2, changes color if editing)
        if self.editing_param:
            self.right_panel.setStyleSheet("QFrame { background: #111111; border-left: 1px solid #1a1a1a; border-top: 1px solid #ffaa00; }")
        else:
            self.right_panel.setStyleSheet("QFrame { background: #080808; border-left: 1px solid #1a1a1a; border-top: 1px solid #336699; }")
        
        # View rows
        for i, row in enumerate(self.view_rows):
            color = self.view_items[i][2]
            checked = self.view_flags[i]
            is_focused = (i == self.view_idx)
            
            if is_focused:
                row.setStyleSheet(f"border-radius: 2px; background: #111111; border: 1px solid {color}; margin-bottom: 3px;")
            elif checked:
                row.setStyleSheet("border-radius: 2px; background: #0e0e0e; border: 1px solid #282828; margin-bottom: 3px;")
            else:
                row.setStyleSheet("border-radius: 2px; background: #080808; border: 1px solid #161616; margin-bottom: 3px;")
            
            chk = self.view_check_icons[i]
            col = self.view_items[i][2]
            if checked:
                chk.setText("✓")
                chk.setStyleSheet(f"border: 1px solid {col}; border-radius: 2px; color: {col}; font-size: 9px; font-weight: bold; font-family:'Consolas'; background: transparent;")
            else:
                chk.setText("")
                chk.setStyleSheet("border: 1px solid #2a2a2a; border-radius: 2px; background: #0a0a0a;")
        
        # Param rows
        for i, row in enumerate(self.param_rows):
            is_focused = (i == self.param_idx)
            val_lbl = self.param_val_labels[i]
            if is_focused:
                if self.editing_param:
                    row.setStyleSheet("border-radius: 2px; background: #221100; border: 1px solid #ffaa00; margin-bottom: 3px;")
                    val_lbl.setStyleSheet("font-size: 18px; font-weight: bold; color: #ffee00; font-family:'Consolas';")
                else:
                    row.setStyleSheet("border-radius: 2px; background: #111111; border: 1px solid #336699; margin-bottom: 3px;")
                    val_lbl.setStyleSheet("font-size: 18px; font-weight: bold; color: #55ccff; font-family:'Consolas';")
            else:
                row.setStyleSheet("border-radius: 2px; background: #080808; border: 1px solid #161616; margin-bottom: 3px;")
                val_lbl.setStyleSheet("font-size: 14px; font-weight: bold; color: #999999; font-family:'Consolas';")

    def _update_param_bar(self, idx):
        fill, track_lay, p = self.param_bar_fills[idx]
        pct = (p["val"] - p["min"]) / max(p["max"] - p["min"], 1e-9)
        pct = max(0.0, min(1.0, pct))
        fill_w = max(1, int(pct * 100))
        empty_w = 100 - fill_w
        track_lay.setStretch(0, fill_w)
        track_lay.setStretch(1, empty_w)

    # ── EC1: VIEW Column ──────────────────────────────────────────────────
    def nav_view(self, direction):
        self.view_idx = max(0, min(len(self.view_items) - 1, self.view_idx + direction))
        self._update_highlight()

    def toggle_current_view(self):
        self.view_flags[self.view_idx] = not self.view_flags[self.view_idx]
        self._update_highlight()
        self.setting_changed.emit("View", list(self.view_flags))

    # ── EC2: PARAMS Column ────────────────────────────────────────────────
    def nav_param(self, direction):
        if self.editing_param:
            self.adjust_param_value(direction)
        else:
            self.param_idx = max(0, min(len(self.params) - 1, self.param_idx + direction))
            self._update_highlight()

    def toggle_param_edit(self):
        self.editing_param = not self.editing_param
        self._update_highlight()
        if not self.editing_param:
            p = self.params[self.param_idx]
            if p["key"] != "CalibEncoder":
                self.setting_changed.emit(p["key"], p["val"])
                self._save_settings()
    def adjust_param_value(self, direction):
        if not self.editing_param: return
        p = self.params[self.param_idx]
        if p["key"] == "CalibEncoder":
            return # Do not adjust on rotate
        p["val"] += direction * p["step"]
        p["val"] = max(p["min"], min(p["max"], p["val"]))
        self.param_val_labels[self.param_idx].setText(p["fmt"].format(p["val"]))
        self._update_param_bar(self.param_idx)
    def _save_settings(self):
        import json
        try:
            saved = {p["key"]: p["val"] for p in self.params}
            with open(self.config_path, "w") as f:
                json.dump(saved, f, indent=4)
        except Exception as e:
            print("Error saving settings:", e)

    def update_debug_info(self, tx_str=None, rx_str=None, fault_oc=False, fault_pl=False, fault_enc=False, soft_limit=False, enc_raw=None):
        if tx_str:
            self.txt_tx.setText(tx_str)
        if rx_str:
            self.txt_rx.setText(rx_str)
        if enc_raw is not None:
            self.lbl_enc_val.setText(str(enc_raw))
            
            
        if fault_oc:
            self.ind_oc.setStyleSheet("font-size: 11px; font-weight: bold; color: #fff; background: #ff0000; border: 1px solid #ff5555; border-radius: 2px; padding: 4px;")
        else:
            self.ind_oc.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
            
        if fault_pl:
            self.ind_pl.setStyleSheet("font-size: 11px; font-weight: bold; color: #fff; background: #ff0000; border: 1px solid #ff5555; border-radius: 2px; padding: 4px;")
        else:
            self.ind_pl.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
            
        if fault_enc:
            self.ind_enc.setStyleSheet("font-size: 11px; font-weight: bold; color: #fff; background: #ff0000; border: 1px solid #ff5555; border-radius: 2px; padding: 4px;")
        else:
            self.ind_enc.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
            
        if soft_limit:
            self.ind_sl.setStyleSheet("font-size: 11px; font-weight: bold; color: #000; background: #ffaa00; border: 1px solid #ffff00; border-radius: 2px; padding: 4px;")
        else:
            self.ind_sl.setStyleSheet("font-size: 11px; font-weight: bold; color: #444; background: #111; border: 1px solid #333; border-radius: 2px; padding: 4px;")
