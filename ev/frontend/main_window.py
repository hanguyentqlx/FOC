# -*- coding: utf-8 -*-
# frontend/main_window.py — FOC Dashboard (Angle-Triggered Oscilloscope & Diagnostics)
import sys
import math
import numpy as np

import math
def draw_poly_fast(p, xs, ys):
    L = len(xs)
    if L > 800:
        stride = L // 800
        xs = xs[::stride]
        ys = ys[::stride]
    pts = QtGui.QPolygon([QtCore.QPoint(int(x), int(y)) for x, y in zip(xs, ys)])
    p.drawPolyline(pts)


import time
from collections import deque
import threading
import queue
import serial
from PyQt5 import QtWidgets, QtCore, QtGui
from backend.uart_reader import STM32UARTReader
from backend.hardware_input import EncoderControl
from frontend.widgets import RadialGauge, PowerMeterPanel, MosfetStatusWidget, SettingsWidget

POLE_PAIRS = 5.0

# Configuration for EC11 Rotary Encoders
# EC(1) pins
ENC1_CLK = 17
ENC1_DT = 27
ENC1_SW = 22

# EC(2) pins (currently unused, kept for reference)
ENC2_CLK = 23
ENC2_DT = 24
ENC2_SW = 25

# Active encoder selection (using EC1 to control both X and Y axis via click toggle)
ENC_CLK = ENC1_CLK
ENC_DT = ENC1_DT
ENC_SW = ENC1_SW

class WaveformWidget(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        # Không set minimumHeight cứng — để layout tự quyết định
        self._w_cache = 0
        self.raw_mode = False
        self._last_trigger_src = "WAIT"
        
        # Zoom Parameters
        self._zoom_x_samples = 160
        self._zoom_y = 1.0
        self._zoom_axis = "X"
        
        # Offset Parameters (EC2)
        self._offset_a = 0.0
        self._offset_b = 0.0
        self._offset_c = 0.0
        self._ec2_channel = "A"
        self.is_current_mode = False
        
        self._acq_max = 3000
        # EMA persistence buffers
        self._avg_a = None
        self._avg_b = None
        self._avg_c = None
        self._auto_scale_peak = -1.0
        self._active = False
        self._instant_amp = 0.0
        self._latest_batch = None
        self._phase_a = np.zeros(self._zoom_x_samples, dtype=np.float32)
        self._phase_b = np.zeros(self._zoom_x_samples, dtype=np.float32)
        self._phase_c = np.zeros(self._zoom_x_samples, dtype=np.float32)
        self._phase_seen = np.zeros(self._zoom_x_samples, dtype=np.float32)
        
        empty = np.zeros(0, dtype=np.float32)
        self._buffers = (empty, empty, empty, empty, empty)

    def _ensure_phase_scope(self):
        bins = max(40, int(self._zoom_x_samples))
        if len(self._phase_a) == bins:
            return
        self._phase_a = np.zeros(bins, dtype=np.float32)
        self._phase_b = np.zeros(bins, dtype=np.float32)
        self._phase_c = np.zeros(bins, dtype=np.float32)
        self._phase_seen = np.zeros(bins, dtype=np.float32)

    def _update_phase_scope(self, angles, a, b, c):
        self._ensure_phase_scope()
        if len(a) == 0:
            return

        bins = len(self._phase_a)
        valid = (
            np.isfinite(angles)
            & np.isfinite(a)
            & np.isfinite(b)
            & np.isfinite(c)
        )
        if not np.any(valid):
            return

        angles = np.mod(angles[valid], 65536.0)
        a = a[valid]
        b = b[valid]
        c = c[valid]
        idxs = np.floor(angles * (bins / 65536.0)).astype(np.int32)
        idxs = np.clip(idxs, 0, bins - 1)

        alpha = 0.90
        for idx, va, vb, vc in zip(idxs, a, b, c):
            if self._phase_seen[idx] < 0.5:
                self._phase_a[idx] = va
                self._phase_b[idx] = vb
                self._phase_c[idx] = vc
            else:
                self._phase_a[idx] += alpha * (va - self._phase_a[idx])
                self._phase_b[idx] += alpha * (vb - self._phase_b[idx])
                self._phase_c[idx] += alpha * (vc - self._phase_c[idx])
            self._phase_seen[idx] = 1.0

    def _phase_scope_snapshot(self):
        self._ensure_phase_scope()
        bins = len(self._phase_a)
        seen = self._phase_seen > 0.5
        if int(np.count_nonzero(seen)) < 8:
            return None

        x = np.arange(bins, dtype=np.float32)
        known = x[seen]

        def fill_missing(arr):
            if len(known) >= bins:
                return arr.copy()
            vals = arr[seen]
            known_ext = np.concatenate((known[-1:] - bins, known, known[:1] + bins))
            vals_ext = np.concatenate((vals[-1:], vals, vals[:1]))
            return np.interp(x, known_ext, vals_ext).astype(np.float32)

        da = fill_missing(self._phase_a)
        db = fill_missing(self._phase_b)
        dc = fill_missing(self._phase_c)
        dang = np.linspace(0.0, 65536.0, bins, endpoint=False, dtype=np.float32)
        return da, db, dc, dang

    def _angle_cycle_window(self, a, b, c, ang):
        n = len(a)
        win = int(self._zoom_x_samples)
        if n < 20:
            return None

        raw = np.asarray(ang, dtype=np.float32)
        valid = (
            np.isfinite(raw)
            & np.isfinite(a)
            & np.isfinite(b)
            & np.isfinite(c)
        )
        if int(np.count_nonzero(valid)) < 20:
            return None

        raw = raw[valid]
        va = np.asarray(a, dtype=np.float32)[valid]
        vb = np.asarray(b, dtype=np.float32)[valid]
        vc = np.asarray(c, dtype=np.float32)[valid]

        unwrapped = raw.astype(np.float32).copy()
        offset = 0.0
        for i in range(1, len(unwrapped)):
            delta = raw[i] - raw[i - 1]
            if delta < -32768.0:
                offset += 65536.0
            elif delta > 32768.0:
                offset -= 65536.0
            unwrapped[i] = raw[i] + offset

        diffs = np.diff(unwrapped)
        moving = diffs[np.abs(diffs) > 1.0]
        if len(moving) < 8:
            return None
        direction = 1.0 if float(np.median(moving)) >= 0.0 else -1.0
        phase_pos = unwrapped * direction

        order = np.argsort(phase_pos)
        phase_pos = phase_pos[order]
        va = va[order]
        vb = vb[order]
        vc = vc[order]

        unique_phase, unique_idx = np.unique(phase_pos, return_index=True)
        if len(unique_phase) < 20:
            return None
        va = va[unique_idx]
        vb = vb[unique_idx]
        vc = vc[unique_idx]

        num_cycles = max(0.2, win / 200.0)
        latest_boundary = math.floor(float(unique_phase[-1]) / 65536.0) * 65536.0
        if latest_boundary <= unique_phase[0] + 65536.0 * num_cycles:
            return None

        end_phase = latest_boundary
        start_phase = end_phase - 65536.0 * num_cycles

        target = np.linspace(start_phase, end_phase, win, endpoint=False, dtype=np.float32)
        da = np.interp(target, unique_phase, va).astype(np.float32)
        db = np.interp(target, unique_phase, vb).astype(np.float32)
        dc = np.interp(target, unique_phase, vc).astype(np.float32)

        if win >= 8:
            def smooth(arr):
                padded = np.concatenate((arr[-1:], arr, arr[:1]))
                return (0.20 * padded[:-2] + 0.60 * padded[1:-1] + 0.20 * padded[2:]).astype(np.float32)
            da = smooth(da)
            db = smooth(db)
            dc = smooth(dc)

        dang = np.mod(direction * np.linspace(0.0, 65536.0 * num_cycles, win, endpoint=False, dtype=np.float32), 65536.0)
        return da, db, dc, dang, "ANGLE-FIXED"

    def set_batch(self, angles, pas, pbs, pcs, syncs):
        pas_np = np.array(pas, dtype=np.float32)
        pbs_np = np.array(pbs, dtype=np.float32)
        pcs_np = np.array(pcs, dtype=np.float32)
        angles_np = np.array(angles, dtype=np.float32)
        syncs_np = np.array(syncs, dtype=np.float32)

        self._latest_batch = (
            pas_np,
            pbs_np,
            pcs_np,
            angles_np,
            syncs_np,
        )

        old_a, old_b, old_c, old_ang, old_sync = self._buffers
        
        a   = np.concatenate((old_a,    pas_np))[-self._acq_max:]
        b   = np.concatenate((old_b,    pbs_np))[-self._acq_max:]
        c   = np.concatenate((old_c,    pcs_np))[-self._acq_max:]
        ang = np.concatenate((old_ang,  angles_np))[-self._acq_max:]
        syn = np.concatenate((old_sync, syncs_np))[-self._acq_max:]
        
        self._buffers = (a, b, c, ang, syn)

    def paintEvent(self, event):
        if self._w_cache == 0:
            self._w_cache = self.width()
            
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing, False)
        
        w = self.width()
        h = self.height()
        
        # 1. Pure black telemetry background
        p.fillRect(self.rect(), QtGui.QColor(0, 0, 0))
        
        margin_left = 52
        margin_right = 15
        margin_top = 18  # room for legend strip
        margin_bottom = 18
        subplot_spacing = 1  # thin separator
        
        plot_width = w - margin_left - margin_right
        
        active_plots = []
        if self.show_pwm:
            active_plots.append('pwm')
        if self.show_angle:
            active_plots.append('angle')
            
        if not active_plots:
            return
            
        num_plots = len(active_plots)
        total_plot_height = h - margin_top - margin_bottom - (subplot_spacing * (num_plots - 1))
        weights = [1 if p == "angle" else 4 for p in active_plots]
        weight_sum = sum(weights) if sum(weights) > 0 else 1
        subplots = []
        current_y = margin_top
        for ptype, w in zip(active_plots, weights):
            h_sub = max(20.0, total_plot_height * w / weight_sum)
            subplots.append((ptype, current_y, current_y + h_sub, h_sub))
            current_y += h_sub + subplot_spacing
        
        # Draw dark panel + micro grid for each subplot
        mono = QtGui.QFont("Consolas", 7)
        for ptype, sub_top, sub_bot, h_sub in subplots:
            # Panel background — slightly off-black
            p.fillRect(QtCore.QRect(margin_left, int(sub_top), plot_width, int(h_sub)),
                       QtGui.QColor(6, 6, 6))
            
            # Micro grid — very subtle
            grid_col = QtGui.QColor(28, 28, 28)
            p.setPen(QtGui.QPen(grid_col, 1, QtCore.Qt.SolidLine))
            for i in range(1, 10):
                x = margin_left + int(plot_width * i / 10)
                p.drawLine(x, int(sub_top), x, int(sub_bot))
            for i in range(1, 4):
                y = int(sub_top + h_sub * i / 4)
                p.drawLine(margin_left, y, margin_left + plot_width, y)
            
            # Zero axis — slightly brighter
            p.setPen(QtGui.QPen(QtGui.QColor(45, 45, 45), 1))
            cy = int(sub_top + h_sub / 2.0)
            p.drawLine(margin_left, cy, margin_left + plot_width, cy)
            
            # Outer border
            p.setPen(QtGui.QPen(QtGui.QColor(35, 35, 35), 1))
            p.drawRect(QtCore.QRect(margin_left, int(sub_top), plot_width, int(h_sub)))
        
        # 2. Extract atomic buffers
        a, b, c, ang, syn = self._buffers
        n = len(a)

        if n < self._zoom_x_samples + 10:
            da = np.zeros(self._zoom_x_samples, dtype=np.float32)
            db = np.zeros(self._zoom_x_samples, dtype=np.float32)
            dc = np.zeros(self._zoom_x_samples, dtype=np.float32)
            dang = np.zeros(self._zoom_x_samples, dtype=np.float32)
        else:
            if self.is_current_mode:
                if self._active:
                    ti = n - self._zoom_x_samples
                    da = a[ti : ti + self._zoom_x_samples]
                    db = b[ti : ti + self._zoom_x_samples]
                    dc = c[ti : ti + self._zoom_x_samples]
                    dang = ang[ti : ti + self._zoom_x_samples]
                    self._last_trigger_src = "ROLLING"
                else:
                    if self._avg_a is not None:
                        self._avg_a *= 0.7
                        self._avg_b *= 0.7
                        self._avg_c *= 0.7
                        if np.max(np.abs(self._avg_a)) < 5.0:
                            self._avg_a = None
 
                    if self._avg_a is not None:
                        da, db, dc = self._avg_a, self._avg_b, self._avg_c
                        dang = getattr(self, '_last_dang', np.zeros(self._zoom_x_samples, dtype=np.float32))
                        self._last_trigger_src = "FADING"
                    else:
                        da = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        db = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        dc = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        dang = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        self._last_trigger_src = "STOPPED"
            elif self.raw_mode:
                start = n - self._zoom_x_samples
                da = a[start : start + self._zoom_x_samples]
                db = b[start : start + self._zoom_x_samples]
                dc = c[start : start + self._zoom_x_samples]
                dang = ang[start : start + self._zoom_x_samples]
                self._last_trigger_src = "RAW"
                self._avg_a = None
            elif self._active:
                locked = self._angle_cycle_window(a, b, c, ang)
                if locked is not None:
                    da, db, dc, dang, trig_src = locked
                    self._last_trigger_src = trig_src
                else:
                    start = n - self._zoom_x_samples
                    da = a[start : start + self._zoom_x_samples]
                    db = b[start : start + self._zoom_x_samples]
                    dc = c[start : start + self._zoom_x_samples]
                    dang = ang[start : start + self._zoom_x_samples]
                    self._last_trigger_src = "ROLLING-LIVE"
                self._avg_a = None
            else:
                # Wrap Trigger detection (improved for 32767 CPR)
                raw_d = np.diff(ang)
                fwd   = np.where(raw_d < -15000)[0]
                rev   = np.where(raw_d >  15000)[0]
                all_w = np.sort(np.concatenate((fwd, rev)))
                valid = all_w[all_w + self._zoom_x_samples + 2 < n]
                
                # BUGFIX: KHI MOTOR DUNG LAI, BAN GHI SE NGUNG TAO RA WRAP MOI
                # Neu khong loai bo wrap cu, UI se hien thi lai song cu cho den khi no bi day khoi buffer (vai giay).
                # Chi chap nhan wrap xay ra gan day (trong vong 3 khung hinh).
                valid = valid[n - valid <= 3 * self._zoom_x_samples]

                is_slow = getattr(self, 'is_slow', False)
                if self._active and len(valid) > 0 and not is_slow:
                    ti = int(valid[-1])
                    da_r = a[ti : ti + self._zoom_x_samples]
                    db_r = b[ti : ti + self._zoom_x_samples]
                    dc_r = c[ti : ti + self._zoom_x_samples]
                    self._last_dang = ang[ti : ti + self._zoom_x_samples]
 
                    ALPHA = 0.25
                    if self._avg_a is None or len(self._avg_a) != self._zoom_x_samples:
                        self._avg_a = da_r.copy().astype(np.float32)
                        self._avg_b = db_r.copy().astype(np.float32)
                        self._avg_c = dc_r.copy().astype(np.float32)
                    else:
                        self._avg_a = ALPHA * da_r + (1 - ALPHA) * self._avg_a
                        self._avg_b = ALPHA * db_r + (1 - ALPHA) * self._avg_b
                        self._avg_c = ALPHA * dc_r + (1 - ALPHA) * self._avg_c
 
                    da, db, dc = self._avg_a, self._avg_b, self._avg_c
                    dang = self._last_dang
                    self._last_trigger_src = "WRAP+EMA"
                elif self._active:
                    # ROLLING mode: continuous right-to-left scroll when slow or stalled
                    ti = n - self._zoom_x_samples
                    da = a[ti : ti + self._zoom_x_samples]
                    db = b[ti : ti + self._zoom_x_samples]
                    dc = c[ti : ti + self._zoom_x_samples]
                    dang = ang[ti : ti + self._zoom_x_samples]
                    self._last_trigger_src = "ROLLING"
                    self._avg_a = None # Reset EMA
                else:
                    # Decay to zero if inactive
                    if self._avg_a is not None:
                        self._avg_a *= 0.7
                        self._avg_b *= 0.7
                        self._avg_c *= 0.7
                        if np.max(np.abs(self._avg_a)) < 5.0:
                            self._avg_a = None
 
                    if self._avg_a is not None:
                        da, db, dc = self._avg_a, self._avg_b, self._avg_c
                        dang = getattr(self, '_last_dang', np.zeros(self._zoom_x_samples, dtype=np.float32))
                        self._last_trigger_src = "FADING"
                    else:
                        da = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        db = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        dc = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        dang = np.zeros(self._zoom_x_samples, dtype=np.float32)
                        self._last_trigger_src = "STOPPED"
        # Scaling physics
        half_h_sub = h_sub * 0.5
        peak = max(np.max(np.abs(da)), np.max(np.abs(db)), np.max(np.abs(dc)))
        
        if not hasattr(self, '_max_observed_peak') or self._max_observed_peak <= 100.0:
            self._max_observed_peak = 1000.0
            
        if self._active:
            if peak > self._max_observed_peak:
                self._max_observed_peak = peak
            else:
                self._max_observed_peak = max(100.0, self._max_observed_peak * 0.9995 + peak * 0.0005)
                
        scale = ((half_h_sub * 0.9) / self._max_observed_peak) * self._zoom_y
        
        # Telemetry color palette
        colors = [
            QtGui.QColor(255, 60, 60),    # U: Đỏ
            QtGui.QColor(0, 240, 240),    # V: Xanh ngọc
            QtGui.QColor(255, 220, 0),    # W: Vàng
        ]
        xs = np.linspace(margin_left, margin_left + plot_width, self._zoom_x_samples, dtype=np.int32)
        offsets = [self._offset_a, self._offset_b, self._offset_c]
        
        for ptype, sub_top, sub_bot, h_sub in subplots:
            half_h_sub = h_sub / 2.0
            if ptype == 'pwm':
                # Draw PWM Phase Voltages - 1px width
                for arr, col, offset in zip([da, db, dc], colors, offsets):
                    p.setPen(QtGui.QPen(col, 1, QtCore.Qt.SolidLine))
                    ys = int(sub_top + half_h_sub) - arr * scale - offset
                    draw_poly_fast(p, xs, ys)
                
                # Y-axis labels
                v_max = (self._max_observed_peak / 1000.0) / self._zoom_y
                unit = "A" if self.is_current_mode else "V"
                p.setPen(QtGui.QColor(70, 70, 70))
                p.setFont(mono)
                p.drawText(2, int(sub_top + 10), f"+{v_max:.1f}")
                p.drawText(2, int(sub_top + half_h_sub + 4), "0")
                p.drawText(2, int(sub_bot - 2), f"-{v_max:.1f}")
                
                # Inline legend: colored dash + label for each phase
                phase_labels = ["Iu", "Iv", "Iw"] if self.is_current_mode else ["Vu", "Vv", "Vw"]
                lx = margin_left + 6
                legend_y = int(sub_top + 11)
                for lbl, col in zip(phase_labels, colors):
                    p.setPen(QtGui.QPen(col, 2))
                    p.drawLine(lx, legend_y - 4, lx + 14, legend_y - 4)
                    p.setPen(col)
                    p.drawText(lx + 16, legend_y, lbl)
                    lx += 46
                
            elif ptype == 'angle':
                # Draw Encoder Angle — cyan sawtooth
                ang_h = sub_bot - sub_top
                ang_center = sub_top + ang_h / 2.0
                
                # Auto scale logic with padding
                min_ang = float(np.min(dang))
                max_ang = float(np.max(dang))
                val_range = max_ang - min_ang
                if val_range < 100:
                    val_range = 100
                pad = val_range * 0.1
                plot_min = min_ang - pad
                plot_max = max_ang + pad
                
                ang_scale_factor = ang_h / (plot_max - plot_min)
                ys_ang = sub_bot - (dang - plot_min) * ang_scale_factor
                
                p.setRenderHint(QtGui.QPainter.Antialiasing, False)
                has_enc_data = max_ang > 10
                if has_enc_data:
                    p.setPen(QtGui.QPen(QtGui.QColor(0, 220, 220), 1, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
                else:
                    # No signal — draw dashed flat line at center so panel is visible
                    ys_ang = np.full(self._zoom_x_samples, ang_center, dtype=np.float32)
                    p.setPen(QtGui.QPen(QtGui.QColor(0, 100, 100), 1, QtCore.Qt.DashLine))
                draw_poly_fast(p, xs, ys_ang)
                p.setRenderHint(QtGui.QPainter.Antialiasing, False)
                
                # Y labels (Dynamic Auto-Scale)
                p.setPen(QtGui.QColor(70, 70, 70))
                p.setFont(mono)
                
                if plot_max > 1000:
                    p.drawText(2, int(sub_top + 10), f"{plot_max/1000:.1f}k")
                    p.drawText(2, int(sub_top + ang_h / 2 + 4), f"{(plot_max+plot_min)/2000:.1f}k")
                    p.drawText(2, int(sub_bot - 2), f"{plot_min/1000:.1f}k")
                else:
                    p.drawText(2, int(sub_top + 10), f"{plot_max:.0f}")
                    p.drawText(2, int(sub_top + ang_h / 2 + 4), f"{(plot_max+plot_min)/2:.0f}")
                    p.drawText(2, int(sub_bot - 2), f"{plot_min:.0f}")
                
                # Legend strip
                lx = margin_left + 6
                legend_y = int(sub_top + 12)
                p.setPen(QtGui.QPen(QtGui.QColor(0, 220, 220), 1))
                p.drawLine(lx, legend_y - 4, lx + 12, legend_y - 4)
                p.setPen(QtGui.QColor(0, 220, 220))
                p.drawText(lx + 14, legend_y, "Encoder")
        
        # X time axis labels
        p.setPen(QtGui.QColor(70, 70, 70))
        t_total_ms = self._zoom_x_samples * 0.2
        p.drawText(margin_left, h - 4, "0")
        p.drawText(margin_left + int(plot_width * 0.25) - 8, h - 4, f"{t_total_ms * 0.25:.0f}")
        p.drawText(margin_left + int(plot_width * 0.5) - 8, h - 4, f"{t_total_ms * 0.5:.0f}")
        p.drawText(margin_left + int(plot_width * 0.75) - 8, h - 4, f"{t_total_ms * 0.75:.0f}")
        p.drawText(margin_left + plot_width - 24, h - 4, f"{t_total_ms:.0f}ms")
        
        # Active zoom mode overlay — compact pill at top-right of widget
        p.save()
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QBrush(QtGui.QColor(20, 20, 20, 220)))
        p.drawRoundedRect(margin_left + plot_width - 148, 1, 150, 14, 3, 3)
        
        p.setFont(QtGui.QFont("Consolas", 7))
        zoom_text_col = QtGui.QColor(200, 200, 0) if self._zoom_axis == "X" else QtGui.QColor(0, 200, 200)
        p.setPen(zoom_text_col)
        
        if self._zoom_axis == "X":
            text = f"X: {self._zoom_x_samples}smp  ({t_total_ms:.0f}ms)"
        else:
            text = f"Y: {self._zoom_y:.1f}x amp"
        p.drawText(margin_left + plot_width - 144, 11, text)
        
        # OFFSET indicator
        p.setBrush(QtGui.QBrush(QtGui.QColor(20, 20, 20, 220)))
        p.setPen(QtCore.Qt.NoPen)
        p.drawRoundedRect(margin_left, 1, 120, 14, 3, 3)
        
        if self._ec2_channel == "U":
            off_col = colors[0]; off_val = self._offset_a
            off_lbl = "Iu" if self.is_current_mode else "Vu"
        elif self._ec2_channel == "V":
            off_col = colors[1]; off_val = self._offset_b
            off_lbl = "Iv" if self.is_current_mode else "Vv"
        else:
            off_col = colors[2]; off_val = self._offset_c
            off_lbl = "Iw" if self.is_current_mode else "Vw"
        p.setPen(off_col)
        p.drawText(margin_left + 4, 11, f"OFF [{off_lbl}]: {off_val:+.0f}px")
        p.restore()
        
        # 6. Draw bottom measurement status bar
        p.fillRect(QtCore.QRect(0, h - 25, w, 25), QtGui.QColor(20, 20, 30))
        p.setPen(QtGui.QPen(QtGui.QColor(40, 40, 60), 1))
        p.drawLine(0, h - 25, w, h - 25)
        
        p.setPen(QtGui.QColor(150, 150, 180))
        p.setFont(QtGui.QFont("Consolas", 8, QtGui.QFont.Bold))
        
        # Calculate statistics
        vpp = v_max * 2.0
        vrms = v_max / math.sqrt(2.0)
        
        # Estimate frequency from parent's displayed speed
        parent = self.parentWidget()
        if parent and hasattr(parent, '_rpm_display'):
            rpm = parent._rpm_display
            freq = (rpm / 60.0) * POLE_PAIRS if rpm > 5 else 0.0
        else:
            freq = 0.0
            
        if getattr(self, 'is_current_mode', False):
            stats_text = f" Ipp: {vpp:.2f}A   Irms: {vrms:.2f}A   Freq: {freq:.1f}Hz   TRIG: {self._last_trigger_src}"
        else:
            stats_text = f" Vpp: {vpp:.2f}V   Vrms: {vrms:.2f}V   Freq: {freq:.1f}Hz   TRIG: {self._last_trigger_src}"
        p.drawText(8, h - 8, stats_text)
        
        p.end()


class ThreePhaseCurrentGraphWidget(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(260)
        self._zoom_x_samples = 200 # Represents time window in 10ms steps (e.g. 200 = 2.0s)
        self._zoom_y = 1.0
        self._zoom_axis = "X"
        self._active = False
        
        # Thread lock for deques access
        self.lock = threading.Lock()
        
        # Rolling deques
        self.bt = deque()
        self.bIa = deque()
        self.bIb = deque()
        self.bIc = deque()
        self.bIalpha = deque()
        self.bIbeta = deque()
        self.bId = deque()
        self.bIq = deque()
        self.raw_ang = deque()
        self.raw_ia = deque()
        self.raw_ib = deque()
        self.raw_ic = deque()
        
        self.t0 = time.time()
        
        # EMA filter state
        self._id_filt = 0.0
        self._iq_filt = 0.0
        
        # Compatibility attributes for encoders
        self._ec2_channel = "A"
        self._offset_a = 0.0
        self._offset_b = 0.0
        self._offset_c = 0.0
        self.raw_mode = False
        self.is_slow = False
        self.is_current_mode = True
        
        self.show_abc = True
        self.show_alphabeta = False
        self.show_dq = False

    def reset(self):
        with self.lock:
            self.bt.clear()
            self.bIa.clear()
            self.bIb.clear()
            self.bIc.clear()
            self.bIalpha.clear()
            self.bIbeta.clear()
            self.bId.clear()
            self.bIq.clear()
            self.raw_ang.clear()
            self.raw_ia.clear()
            self.raw_ib.clear()
            self.raw_ic.clear()
            self._id_filt = 0.0
            self._iq_filt = 0.0
            self.t0 = time.time()

    def _angle_cycle_window(self):
        with self.lock:
            if len(self.raw_ia) < 20:
                return None
            raw = np.array(self.raw_ang, dtype=np.float32)
            ia = np.array(self.raw_ia, dtype=np.float32)
            ib = np.array(self.raw_ib, dtype=np.float32)
            ic = np.array(self.raw_ic, dtype=np.float32)

        win = int(self._zoom_x_samples)
        valid = (
            np.isfinite(raw)
            & np.isfinite(ia)
            & np.isfinite(ib)
            & np.isfinite(ic)
        )
        if int(np.count_nonzero(valid)) < 20:
            return None

        raw = raw[valid]
        ia = ia[valid]
        ib = ib[valid]
        ic = ic[valid]

        unwrapped = raw.copy()
        offset = 0.0
        for i in range(1, len(unwrapped)):
            delta = raw[i] - raw[i - 1]
            if delta < -32768.0:
                offset += 65536.0
            elif delta > 32768.0:
                offset -= 65536.0
            unwrapped[i] = raw[i] + offset

        diffs = np.diff(unwrapped)
        moving = diffs[np.abs(diffs) > 1.0]
        if len(moving) < 8:
            return None
        direction = 1.0 if float(np.median(moving)) >= 0.0 else -1.0
        phase_pos = unwrapped * direction

        order = np.argsort(phase_pos)
        phase_pos = phase_pos[order]
        ia = ia[order]
        ib = ib[order]
        ic = ic[order]

        unique_phase, unique_idx = np.unique(phase_pos, return_index=True)
        if len(unique_phase) < 20:
            return None
        ia = ia[unique_idx]
        ib = ib[unique_idx]
        ic = ic[unique_idx]

        num_cycles = max(0.2, win / 200.0)
        latest_boundary = math.floor(float(unique_phase[-1]) / 65536.0) * 65536.0
        if latest_boundary <= unique_phase[0] + 65536.0 * num_cycles:
            return None

        end_phase = latest_boundary
        start_phase = end_phase - 65536.0 * num_cycles

        target = np.linspace(start_phase, end_phase, win, endpoint=False, dtype=np.float32)
        da = np.interp(target, unique_phase, ia if "ia" in locals() else va).astype(np.float32)
        db = np.interp(target, unique_phase, ib if "ib" in locals() else vb).astype(np.float32)
        dc = np.interp(target, unique_phase, ic if "ic" in locals() else vc).astype(np.float32)


        if win >= 8:
            def smooth(arr):
                padded = np.concatenate((arr[-1:], arr, arr[:1]))
                return (0.15 * padded[:-2] + 0.70 * padded[1:-1] + 0.15 * padded[2:]).astype(np.float32)
            da = smooth(da)
            db = smooth(db)
            dc = smooth(dc)

        return da, db, dc

    def set_batch(self, angles, ias, ibs, ics, syncs=None):
        if len(ias) == 0:
            return
            
        # Downsample to 500Hz for low-latency load/throttle diagnostics.
        parent = self.parentWidget()
        sr = 5000.0
        if parent and hasattr(parent, '_packet_sample_rate'):
            sr = parent._packet_sample_rate
            
        stride = int(sr / 500.0)
        if stride < 1:
            stride = 1
            
        # Convert lists to NumPy arrays for vectorized Clarke & Park
        ias_amp = np.array(ias, dtype=np.float32) / 1000.0
        ibs_amp = np.array(ibs, dtype=np.float32) / 1000.0
        ics_amp = np.array(ics, dtype=np.float32) / 1000.0
        angles_np = np.array(angles, dtype=np.float32)
        
        # Clarke Transform
        ialphas = ias_amp
        ibetas = 0.577350269 * ias_amp + 1.154700538 * ibs_amp
        
        # Park Transform
        thetas = angles_np * (2.0 * np.pi / 65536.0)
        sins = np.sin(thetas)
        coss = np.cos(thetas)
        
        ids = ialphas * coss + ibetas * sins
        iqs = -ialphas * sins + ibetas * coss
        
        # Calculate time offset and append
        now = time.time()
        elapsed = now - self.t0
        n_samples = len(ias)
        
        with self.lock:
            for idx in range(n_samples):
                self.raw_ang.append(angles_np[idx])
                self.raw_ia.append(ias_amp[idx])
                self.raw_ib.append(ibs_amp[idx])
                self.raw_ic.append(ics_amp[idx])
            raw_max = 3000
            while len(self.raw_ia) > raw_max:
                self.raw_ang.popleft()
                self.raw_ia.popleft()
                self.raw_ib.popleft()
                self.raw_ic.popleft()

            for idx in range(0, n_samples, stride):
                t_sample = elapsed - (n_samples - 1 - idx) / sr
                
                # EMA filters
                self._id_filt = self._id_filt * 0.95 + ids[idx] * 0.05
                self._iq_filt = self._iq_filt * 0.95 + iqs[idx] * 0.05
                
                self.bt.append(t_sample)
                self.bIa.append(ias_amp[idx])
                self.bIb.append(ibs_amp[idx])
                self.bIc.append(ics_amp[idx])
                self.bIalpha.append(ialphas[idx])
                self.bIbeta.append(ibetas[idx])
                self.bId.append(self._id_filt)
                self.bIq.append(self._iq_filt)
                
            # Keep maximum history to 2 seconds (matches zoom window) to improve FPS
            max_hist = 2.0
            while self.bt and self.bt[-1] - self.bt[0] > max_hist:
                self.bt.popleft()
                self.bIa.popleft()
                self.bIb.popleft()
                self.bIc.popleft()
                self.bIalpha.popleft()
                self.bIbeta.popleft()
                self.bId.popleft()
                self.bIq.popleft()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing, False)
        
        W = self.width()
        H = self.height()
        
        # 1. Dark grid background
        p.fillRect(self.rect(), QtGui.QColor(10, 10, 16))
        
        # Dimensions
        margin_left = 60
        margin_right = 65
        margin_top = 10
        margin_bottom = 22
        subplot_spacing = 12
        
        plot_width = W - margin_left - margin_right
        active_plots = []
        if getattr(self, 'show_abc', True):
            active_plots.append('abc')
        if getattr(self, 'show_alphabeta', False):
            active_plots.append('alphabeta')
        if getattr(self, 'show_dq', False):
            active_plots.append('dq')
            
        if not active_plots:
            return
            
        num_plots = len(active_plots)
        total_plot_height = H - margin_top - margin_bottom - (subplot_spacing * (num_plots - 1))
        weights = [1 if p == "angle" else 4 for p in active_plots]
        weight_sum = sum(weights) if sum(weights) > 0 else 1
        subplots = []
        current_y = margin_top
        for ptype, w in zip(active_plots, weights):
            h_sub = max(20.0, total_plot_height * w / weight_sum)
            subplots.append((ptype, current_y, current_y + h_sub, h_sub))
            current_y += h_sub + subplot_spacing
            
        # Draw pure-black telemetry style background + micro grid
        mono = QtGui.QFont("Consolas", 7)
        for ptype, sub_top, sub_bot, h_sub in subplots:
            rect_h = sub_bot - sub_top
            
            # Off-black panel
            p.fillRect(QtCore.QRect(margin_left, int(sub_top), plot_width, int(rect_h)), QtGui.QColor(6, 6, 6))
            
            # Micro grid
            p.setPen(QtGui.QPen(QtGui.QColor(28, 28, 28), 1))
            for i in range(1, 10):
                x = margin_left + int(plot_width * i / 10)
                p.drawLine(x, int(sub_top), x, int(sub_bot))
            for i in range(1, 4):
                y = int(sub_top + rect_h * i / 4)
                p.drawLine(margin_left, y, margin_left + plot_width, y)
            
            # Zero axis
            p.setPen(QtGui.QPen(QtGui.QColor(45, 45, 45), 1))
            cy = int(sub_top + rect_h / 2.0)
            p.drawLine(margin_left, cy, margin_left + plot_width, cy)
            
            # Border
            p.setPen(QtGui.QPen(QtGui.QColor(35, 35, 35), 1))
            p.drawRect(QtCore.QRect(margin_left, int(sub_top), plot_width, int(rect_h)))
        
        # Sliding time window
        win_sec = self._zoom_x_samples / 100.0
        if win_sec < 0.1:
            win_sec = 0.1
            
        has_data = False
        
        # Acquire lock to safely extract snapshots of all deques
        with self.lock:
            if self.bt:
                t_arr = np.array(self.bt, dtype=np.float32)
                bIa_arr = np.array(self.bIa, dtype=np.float32)
                bIb_arr = np.array(self.bIb, dtype=np.float32)
                bIc_arr = np.array(self.bIc, dtype=np.float32)
                bIalpha_arr = np.array(self.bIalpha, dtype=np.float32)
                bIbeta_arr = np.array(self.bIbeta, dtype=np.float32)
                bId_arr = np.array(self.bId, dtype=np.float32)
                bIq_arr = np.array(self.bIq, dtype=np.float32)
            else:
                t_arr = None
                
        if t_arr is not None and len(t_arr) > 0:
            xmax = t_arr[-1]
            xmin = xmax - win_sec
            if xmax < win_sec:
                xmin = 0.0
                xmax = win_sec
                
            # Filter points in visible range
            idx_visible = np.where((t_arr >= xmin) & (t_arr <= xmax))[0]
            if len(idx_visible) >= 2:
                has_data = True
                t_vis = t_arr[idx_visible]
                xs = margin_left + ((t_vis - xmin) / win_sec) * plot_width
                xs = xs.astype(np.int32)
                
        if not has_data:
            xmin = 0.0
            xmax = win_sec
            
        # Auto-scale từng subplot riêng theo biên độ thực tế
        # Minimum 0.2A để không bị nhiễu lấp đầy màn hình, Maximum tự động
        MIN_RANGE = 0.2  # Ampe tối thiểu mỗi chiều
        def _get_limit(arrays, idx):
            """Tính v_limit tự động theo max biên độ thực tế trong vùng nhìn thấy"""
            if not has_data:
                return MIN_RANGE / self._zoom_y
            vals = np.concatenate([a[idx] for a in arrays])
            peak = np.max(np.abs(vals)) if len(vals) > 0 else 0.0
            lim = max(peak * 1.25, MIN_RANGE)  # 25% headroom
            return lim / self._zoom_y
        
        if has_data:
            lim1 = _get_limit([bIa_arr, bIb_arr, bIc_arr], idx_visible)
            lim2 = _get_limit([bIalpha_arr, bIbeta_arr], idx_visible)
            lim3 = _get_limit([bId_arr, bIq_arr], idx_visible)
        else:
            lim1 = lim2 = lim3 = MIN_RANGE

        angle_cycle = self._angle_cycle_window() if getattr(self, 'show_abc', True) else None
        if angle_cycle is not None:
            cyc_ia, cyc_ib, cyc_ic = angle_cycle
            cyc_xs = np.linspace(margin_left, margin_left + plot_width, len(cyc_ia), dtype=np.int32)
            cyc_peak = max(np.max(np.abs(cyc_ia)), np.max(np.abs(cyc_ib)), np.max(np.abs(cyc_ic)))
            lim1 = max(cyc_peak * 1.25, MIN_RANGE) / self._zoom_y
        
        # Telemetry palette
        colors = [
            QtGui.QColor(255, 60, 60),   # Iu / Id  — red
            QtGui.QColor(0, 240, 240),   # Iv / Iq  — cyan
            QtGui.QColor(255, 220, 0),   # Iw       — yellow
            QtGui.QColor(200, 80, 255),  # Ialpha   — purple
            QtGui.QColor(255, 120, 50),  # Ibeta    — orange
        ]
        
        if has_data:
            p.setRenderHint(QtGui.QPainter.Antialiasing, False)
            
            for ptype, s_top, s_bot, h_sub in subplots:
                rect_h = s_bot - s_top
                center_y = s_top + rect_h / 2.0
                
                if ptype == 'abc' and angle_cycle is not None:
                    sy = (rect_h / 2.0 * 0.9) / lim1
                    ys_a = int(center_y) - cyc_ia * sy
                    ys_b = int(center_y) - cyc_ib * sy
                    ys_c = int(center_y) - cyc_ic * sy

                    for ys, col in zip([ys_a, ys_b, ys_c], [colors[0], colors[1], colors[2]]):
                        p.setPen(QtGui.QPen(col, 1, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
                        draw_poly_fast(p, cyc_xs, ys)

                elif ptype == 'abc':
                    sy = (rect_h / 2.0 * 0.9) / lim1
                    ys_a = int(center_y) - bIa_arr[idx_visible] * sy
                    ys_b = int(center_y) - bIb_arr[idx_visible] * sy
                    ys_c = int(center_y) - bIc_arr[idx_visible] * sy
                    
                    for ys, col in zip([ys_a, ys_b, ys_c], [colors[0], colors[1], colors[2]]):
                        p.setPen(QtGui.QPen(col, 1, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
                        draw_poly_fast(p, xs, ys)
                        
                elif ptype == 'alphabeta':
                    sy = (rect_h / 2.0 * 0.9) / lim2
                    ys_alpha = int(center_y) - bIalpha_arr[idx_visible] * sy
                    ys_beta = int(center_y) - bIbeta_arr[idx_visible] * sy
                    
                    for ys, col in zip([ys_alpha, ys_beta], [colors[3], colors[4]]):
                        p.setPen(QtGui.QPen(col, 1, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
                        draw_poly_fast(p, xs, ys)
                        
                elif ptype == 'dq':
                    sy = (rect_h / 2.0 * 0.9) / lim3
                    ys_d = int(center_y) - bId_arr[idx_visible] * sy
                    ys_q = int(center_y) - bIq_arr[idx_visible] * sy
                    
                    for ys, col in zip([ys_d, ys_q], [colors[0], colors[1]]):
                        p.setPen(QtGui.QPen(col, 1, QtCore.Qt.SolidLine, QtCore.Qt.FlatCap))
                        draw_poly_fast(p, xs, ys)
                
        # Y labels + inline legend per subplot
        p.setRenderHint(QtGui.QPainter.Antialiasing, False)
        axis_col = QtGui.QColor(70, 70, 70)
        p.setFont(mono)
        
        for ptype, s_top, s_bot, h_sub in subplots:
            rect_h = s_bot - s_top
            lim = lim1 if ptype == 'abc' else (lim2 if ptype == 'alphabeta' else lim3)
            p.setPen(axis_col)
            p.drawText(2, int(s_top + 10), f"+{lim:.2f}")
            p.drawText(2, int(s_bot - 2), f"-{lim:.2f}")
            
            # Inline legend strip at top of subplot
            lx = margin_left + 6
            legend_y = int(s_top + 12)
            if ptype == 'abc':
                for lbl, col in zip(["Iu","Iv","Iw"], colors[:3]):
                    p.setPen(QtGui.QPen(col, 1))
                    p.drawLine(lx, legend_y - 4, lx + 10, legend_y - 4)
                    p.setPen(col)
                    p.drawText(lx + 12, legend_y, lbl)
                    lx += 36
            elif ptype == 'alphabeta':
                for lbl, col in zip(["Iα","Iβ"], colors[3:]):
                    p.setPen(QtGui.QPen(col, 1))
                    p.drawLine(lx, legend_y - 4, lx + 10, legend_y - 4)
                    p.setPen(col)
                    p.drawText(lx + 12, legend_y, lbl)
                    lx += 36
            elif ptype == 'dq':
                for lbl, col in zip(["Id","Iq"], colors[:2]):
                    p.setPen(QtGui.QPen(col, 1))
                    p.drawLine(lx, legend_y - 4, lx + 10, legend_y - 4)
                    p.setPen(col)
                    p.drawText(lx + 12, legend_y, lbl)
                    lx += 36
                    
        # X time axis
        p.setPen(axis_col)
        p.drawText(margin_left, H - 4, f"{xmin:.1f}s")
        p.drawText(margin_left + int(plot_width * 0.5) - 10, H - 4, f"{xmin + win_sec * 0.5:.1f}s")
        p.drawText(margin_left + plot_width - 28, H - 4, f"{xmax:.1f}s")
        
        # Titles and Legends
        p.setPen(QtGui.QColor(150, 150, 180))
        p.setFont(QtGui.QFont("Segoe UI", 8, QtGui.QFont.Bold))
        lg_x = margin_left + plot_width + 10
        
        for ptype, s_top, s_bot, h_sub in subplots:
            center_y = s_top + (s_bot - s_top)/2.0
            if ptype == 'abc':
                p.drawText(margin_left + 10, int(s_bot - 6), "Iu, Iv, Iw (PHASE CURRENTS)")
                # Removed right legend
                # Removed right legend
                # Removed right legend
            elif ptype == 'alphabeta':
                p.drawText(margin_left + 10, int(s_bot - 6), "Iα, Iβ (STATIONARY CURRENTS)")
                # Removed right legend
                # Removed right legend
            elif ptype == 'dq':
                p.drawText(margin_left + 10, int(s_bot - 6), "Id, Iq (ROTATING FOC CURRENTS)")
                # Removed right legend
                p.setPen(colors[1]); p.drawText(lg_x, int(center_y + 6), "■ Iq")
            p.setPen(QtGui.QColor(150, 150, 180))
        
        # Zoom overlay — compact pill
        p.save()
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QBrush(QtGui.QColor(20, 20, 20, 220)))
        p.drawRoundedRect(margin_left + plot_width - 148, 1, 150, 14, 3, 3)
        p.setFont(QtGui.QFont("Consolas", 7))
        zoom_text_col = QtGui.QColor(200, 200, 0) if self._zoom_axis == "X" else QtGui.QColor(0, 200, 200)
        p.setPen(zoom_text_col)
        if self._zoom_axis == "X":
            if angle_cycle is not None and getattr(self, 'show_abc', True):
                text = "X: ANGLE-FIXED"
            else:
                text = f"X: {win_sec:.1f}s window"
        else:
            text = f"Y: {self._zoom_y:.1f}x amp"
        p.drawText(margin_left + plot_width - 144, 11, text)
        p.restore()
        
        p.end()


class FOCDashboard(QtWidgets.QWidget):
    packet_received = QtCore.pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(800, 480)
        self.resize(800, 480)
        self.data_queue = queue.Queue(maxsize=100)
        # KHÔNG gọi resize() — trên Wayland nó ghi đè fullscreen request
        self.setWindowTitle("FOC DASHBOARD — Inverter Diagnostics")
        self.setStyleSheet("""
            QWidget { background: #0a0a0a; font-family: 'Consolas', monospace; color: #cccccc; }
            QGroupBox { 
                border: 1px solid #222222; border-radius: 3px;
                margin-top: 8px; font-size: 8px; font-weight: bold;
                color: #555555; font-family: 'Consolas';
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
            QPushButton {
                background: #111111; color: #666666; border: 1px solid #222222;
                border-radius: 2px; font-size: 8px; font-family: 'Consolas'; padding: 3px;
            }
            QPushButton:hover { background: #1a1a1a; color: #aaaaaa; border-color: #444444; }
            QSlider::groove:horizontal { height: 3px; background: #222222; }
            QSlider::handle:horizontal { width: 10px; height: 10px; background: #444444; margin: -4px 0; border-radius: 5px; }
            QSlider::sub-page:horizontal { background: #336699; }
        """)
        
        # Defer showFullScreen tới sau khi event loop khởi động
        # Đây là cách duy nhất đáng tin cậy trên Wayland (WayVNC + Wayfire)
        QtCore.QTimer.singleShot(0, self.showFullScreen)
        
        self._rpm = 0
        self._throttle = 0
        self._vq = 0.0
        self._state = 0
        self._pa = 0; self._pb = 0; self._pc = 0
        self._errs = 0
        self._dirty = False
        self._cache_styles = {}
        self._rpm_display = 0.0
        
        self.direction = "N"
        self.drive_mode = "NORMAL"
        self.regen_mode = "OFF"
        
        # Motor Settings & Overcurrent Protection
        self.motor_power_w = 300.0        # Default 300W
        self.overcurrent_limit_a = 15.0   # Default 15A
        self.v_xa = 28.0                  # Default 28V
        self.v_regen_en = 13.0            # Default 13V
        self._oc_triggered = False         # Flag tránh gọi lệnh liên tục
        self._oc_cooldown = 0              # Cooldown timer tránh flicker
        self.is_calibrating = False
        self._last_iq_filt = 0.0          # Giá trị dòng Iq cuối cùng nhận được
        
        self._packet_lock = threading.Lock()
        self._latest_packet = None
        self._pending_packet = None
        self.packet_received.connect(self._handle_packet)
        self._init_ui()
        self._update_direction_ui()
        self._update_drive_mode_ui()
        self._update_regen_mode_ui()
        self._init_uart()
        
        # Initialize Rotary Encoder Control
        self.encoder = EncoderControl(ENC_CLK, ENC_DT, ENC_SW)
        if self.encoder.enabled:
            print("EC11 Encoder 1 initialized successfully.")
            self.encoder.pressed.connect(self._on_enc1_pressed)
            self.encoder.rotate.connect(self._on_enc1_rotate)
            self.encoder.long_pressed.connect(self._on_enc1_long_pressed)
            if hasattr(self.encoder, 'very_long_pressed'):
                self.encoder.very_long_pressed.connect(self._on_enc1_very_long_pressed)
        else:
            print("EC11 Encoder 1 could not be initialized (GPIO not available or error).")
            
        self.encoder2 = EncoderControl(ENC2_CLK, ENC2_DT, ENC2_SW)
        if self.encoder2.enabled:
            print("EC11 Encoder 2 initialized successfully.")
            self.encoder2.pressed.connect(self._on_enc2_pressed)
            self.encoder2.rotate.connect(self._on_enc2_rotate)
            self.encoder2.long_pressed.connect(self._on_enc2_long_pressed)
        else:
            print("EC11 Encoder 2 could not be initialized (GPIO not available or error).")
            
        self.frame_count = 0
        self.last_fps_time = time.time()
        self.last_temp_update = time.time()
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._render)
        self.timer.start(16)
        
        # Start dual-encoder long press polling
        self._start_dual_press_timer()
        
        # Periodic command sender to ensure STM32 never misses the state
        self.cmd_timer = QtCore.QTimer()
        self.cmd_timer.timeout.connect(self._send_drive_command)
        self.cmd_timer.start(200)
    def _update_ui_param(self, key, val):
        for i, p in enumerate(self.settings_page.params):
            if p["key"] == key:
                p["val"] = val
                self.settings_page.param_val_labels[i].setText(p["fmt"].format(val))
                break


    def _init_uart(self):
        # Load EncoderOffset on start
        import json, os
        cfg_path = "ev_settings.json"
        saved_offset = None
        if os.path.exists(cfg_path):
            try:
                with open(cfg_path, "r") as f:
                    saved = json.load(f)
                    if "EncoderOffset" in saved:
                        saved_offset = int(saved["EncoderOffset"])
            except Exception as e:
                print("Error loading offset:", e)
                
        from backend.uart_reader import STM32UARTReader
        self.uart = STM32UARTReader(
            port='/dev/ttyAMA0', 
            baud=2000000, 
            callback=self._queue_packet,
            raw_tx_callback=self._on_raw_tx,
            raw_rx_callback=self._on_raw_rx
        )
        self.uart.start()
        
        if saved_offset is not None:
            # Give UART a moment to start
            import threading, time
            def send_offset():
                time.sleep(0.5)
                self.uart.write_command(11, (saved_offset >> 8) & 0xFF)
                time.sleep(0.01)
                self.uart.write_command(12, saved_offset & 0xFF)
                print(f"Sent Encoder Offset: {saved_offset}")
            threading.Thread(target=send_offset, daemon=True).start()

    def _queue_packet(self, batch_arr):
        try:
            self.data_queue.put_nowait(batch_arr)
        except queue.Full:
            pass

    @QtCore.pyqtSlot(object)
    def _handle_packet(self, args):
        pass # Not used anymore

    def _on_raw_tx(self, pkt_bytes):
        # Format as Hex
        hex_str = " ".join([f"{b:02X}" for b in pkt_bytes])
        # Need to use QTimer.singleShot or signal if we are in another thread, 
        # but uart write_command is called from main thread inside _send_drive_command
        self.settings_page.update_debug_info(tx_str=hex_str)

    def _on_raw_rx(self, pkt_bytes):
        hex_str = " ".join([f"{b:02X}" for b in pkt_bytes])
        # Called from UART thread, so use QMetaObject.invokeMethod to safely update GUI
        QtCore.QMetaObject.invokeMethod(self, "_safe_update_rx", QtCore.Qt.QueuedConnection, QtCore.Q_ARG(str, hex_str))

    @QtCore.pyqtSlot(str)
    def _safe_update_rx(self, hex_str):
        self.settings_page.update_debug_info(rx_str=hex_str)

    def _on_pkt_batch(self, batch):
        self._packet_timer_last = time.time()
        
        last = batch[-1]
        self._rpm = int(last['rpm'])
        
        THROTTLE_ADC_MIN = 400
        THROTTLE_ADC_RANGE = 3800 - 400
        thr_pct = max(0, min(100, (int(last['thr']) - THROTTLE_ADC_MIN) * 100 // THROTTLE_ADC_RANGE))
        
        self._throttle = thr_pct
        self._vq = float(last['vq']) / 100.0
        self._vbus = float(last['vbus']) / 100.0
        self._vsinh = float(last['vsinh']) / 100.0
        self._state = int(last['state']) & 0x7F
        self._enc_raw = int(last['angle'])
        self._pa = int(last['pa'])
        self._pb = int(last['pb'])
        self._pc = int(last['pc'])
        offset = int(last['offset']) if 'offset' in last.dtype.names else 0
        
        if self.is_calibrating:
            if self._state == 1:
                self._has_aligned = True
            elif getattr(self, '_has_aligned', False) and self._state in (0, 3):
                self.is_calibrating = False
                import json, os
                cfg_path = 'ev_settings.json'
                saved = {}
                if os.path.exists(cfg_path):
                    try:
                        with open(cfg_path, 'r') as f:
                            saved = json.load(f)
                    except: pass
                saved['EncoderOffset'] = offset
                try:
                    with open(cfg_path, 'w') as f:
                        json.dump(saved, f, indent=4)
                except: pass
            
            for i, p in enumerate(self.settings_page.params):
                if p['key'] == 'CalibEncoder':
                    self.settings_page.param_val_labels[i].setText(f'LUU: {offset}')
                    break
        
        pas = batch['pa'].astype(float)
        pbs = batch['pb'].astype(float)
        pcs = batch['pc'].astype(float)
        angles = batch['angle'].astype(float)
        ias = batch['ia'].astype(float)
        ibs = batch['ib'].astype(float)
        ics = batch['ic'].astype(float)
        
        syncs = np.where((batch['state'] & 0x80) != 0, 1.0, 0.0)

        if hasattr(self, 'mosfet') and len(pas) > 0:
            self.mosfet.feed_data(pas.tolist(), pbs.tolist(), pcs.tolist())
            
        self._dirty = True
        
        if len(ics) > 0:
            ia_arr = ias / 1000.0
            ib_arr = ibs / 1000.0
            ic_arr = ics / 1000.0
            self._ia_rms = float(np.sqrt(np.mean(ia_arr ** 2)))
            self._ib_rms = float(np.sqrt(np.mean(ib_arr ** 2)))
            self._ic_rms = float(np.sqrt(np.mean(ic_arr ** 2)))
            self._last_iq_filt = max(self._ia_rms, self._ib_rms, self._ic_rms)

        self.waveform.set_batch(angles.tolist(), pas.tolist(), pbs.tolist(), pcs.tolist(), syncs.tolist())
        self.current_waveform.set_batch(angles.tolist(), ias.tolist(), ibs.tolist(), ics.tolist(), syncs.tolist())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'shutdown_overlay') and self.shutdown_overlay.isVisible():
            self.shutdown_overlay.resize(self.size())

    def _render(self):
        self.frame_count += 1
        now = time.time()
        
        batches = []
        while not self.data_queue.empty():
            try:
                batches.append(self.data_queue.get_nowait())
            except queue.Empty:
                break
                
        if batches:
            merged = np.concatenate(batches, axis=0)
            self._on_pkt_batch(merged)

        # FPS calculation
        if now - self.last_fps_time >= 1.0:
            self.lbl_fps.setText(f"{self.frame_count}fps")
            self.frame_count = 0
            self.last_fps_time = now
          
        # Shutdown countdown check
        if getattr(self, 'direction', '') == "OFF":
            if hasattr(self, 'encoder') and getattr(self.encoder, 'is_pressed', False):
                if getattr(self, '_off_press_start', 0) == 0:
                    self._off_press_start = now
                elapsed = now - self._off_press_start
                if elapsed >= 5.0:
                    self.btn_off.setText("BYE!")
                    self.shutdown_overlay.setText("BYE!")
                    self.repaint()
                    import os
                    os.system("sudo shutdown -h now")
                    self._off_press_start = 0
                else:
                    remain = 5 - int(elapsed)
                    self.btn_off.setText(f"TẮT ({remain})")
                    self.shutdown_overlay.setText(str(remain))
                    if not self.shutdown_overlay.isVisible():
                        self.shutdown_overlay.resize(self.size())
                        self.shutdown_overlay.show()
                        self.shutdown_overlay.raise_()
            else:
                if getattr(self, '_off_press_start', 0) > 0:
                    self._off_press_start = 0
                    self.btn_off.setText("OFF")
                    self.shutdown_overlay.hide()
            
        # Forces periodic H-bridge visualizer redrawing to trigger marching ants flow animation
        self.mosfet.update()
        
        # OFFLINE DETECTION
        is_online = False
        if hasattr(self, '_packet_timer_last'):
            if now - self._packet_timer_last < 1.0:
                is_online = True
                
        # State decoding
        st = (self._state & 0x7F) if is_online else -1
        
        # Handle Massive Overlay Warning
        if st == 10 or st == 11:
            self.fault_title.setText("QUÁ DÒNG (OVERCURRENT)")
            self.fault_desc.setText("Phần cứng đã khóa cầu H để bảo vệ.\nVui lòng khởi động lại bo mạch STM32.")
            self.fault_overlay.show()
            self.fault_overlay.raise_()
            self.settings_page.update_debug_info(fault_oc=True, fault_pl=False, fault_enc=False, soft_limit=False, enc_raw=getattr(self, '_enc_raw', 0))
        elif st == 12:
            self.fault_title.setText("MẤT PHA (PHASE LOSS)")
            self.fault_desc.setText("Kiểm tra lại kết nối dây Motor 3 pha (U, V, W).")
            self.fault_overlay.show()
            self.fault_overlay.raise_()
            self.settings_page.update_debug_info(fault_oc=False, fault_pl=True, fault_enc=False, soft_limit=False, enc_raw=getattr(self, '_enc_raw', 0))
        elif st == 13:
            self.fault_title.setText("LỖI ENCODER SPI")
            self.fault_desc.setText("Mất tín hiệu hoặc nhiễu dây SPI MT6826S.\nKiểm tra lại dây SCK, MISO, MOSI, CS.")
            self.fault_overlay.show()
            self.fault_overlay.raise_()
            self.settings_page.update_debug_info(fault_oc=False, fault_pl=False, fault_enc=True, soft_limit=False, enc_raw=getattr(self, '_enc_raw', 0))
        else:
            self.fault_overlay.hide()
            self.settings_page.update_debug_info(fault_oc=False, fault_pl=False, fault_enc=False, soft_limit=False, enc_raw=getattr(self, '_enc_raw', 0))
        
        if getattr(self, '_last_disp_st', None) != st:
            self._last_disp_st = st
            self._is_online = is_online
            if is_online:
                if st == 10:
                    self.lbl_st.setText("OC FAULT")
                    self.lbl_st.setStyleSheet("color:#ff3050; font-size:10px; font-weight:bold; border:none; background:transparent;")
                elif st == 11:
                    self.lbl_st.setText("REGEN FAULT")
                    self.lbl_st.setStyleSheet("color:#ff3050; font-size:10px; font-weight:bold; border:none; background:transparent;")
                elif st == 12:
                    self.lbl_st.setText("PHASE LOSS")
                    self.lbl_st.setStyleSheet("color:#ff3050; font-size:10px; font-weight:bold; border:none; background:transparent;")
                elif st == 13:
                    self.lbl_st.setText("ENC FAULT")
                    self.lbl_st.setStyleSheet("color:#ff3050; font-size:10px; font-weight:bold; border:none; background:transparent;")
                else:
                    self.lbl_st.setText("ONLINE")
                    self.lbl_st.setStyleSheet("color:#39ff14; font-size:10px; font-weight:bold; border:none; background:transparent;")
                self._update_direction_ui()
                self._update_drive_mode_ui()
                self._update_regen_mode_ui()
            else:
                self.lbl_st.setText("OFFLINE")
                self.lbl_st.setStyleSheet("color:#ff3050; font-size:10px; font-weight:bold; border:none; background:transparent;")
            
            btns = [self.btn_eco, self.btn_norm, self.btn_sport, 
                    self.btn_n, self.btn_d, self.btn_r,
                    self.btn_regen_off, self.btn_regen_on]
            for btn in btns:
                btn.setEnabled(is_online)
                if not is_online:
                    btn.setStyleSheet("""
                        QPushButton {
                            background-color: #050508; color: #333344;
                            border: 1px solid #11111a; border-radius: 4px;
                            font-size: 14px; font-weight: bold;
                        }
                    """)
        
        if self._dirty:
            self._dirty = False
            
            # --- RPM Calculation ---
            rpm_raw = float(self._rpm)
            
            # BUGFIX: UI instantly reflects hardware RPM with 0 latency
            self._rpm_display = rpm_raw
            disp_rpm = int(self._rpm_display)
            
            # Update RPM widgets
            self.gauge.set_value(abs(disp_rpm))
            self.lbl_rpm.setText(str(disp_rpm))
            
            # Update KPI card values
            ga = self._throttle
                
            c = "#8888aa" if ga<10 else "#39ff14" if ga<50 else "#ffea00" if ga<80 else "#ff3366"
            self.cards["GA"].setText(f"{ga}%")
            ga_style = f"color:{c}; font-size:12px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;"
            if self._cache_styles.get("GA") != ga_style:
                self.cards["GA"].setStyleSheet(ga_style)
                self._cache_styles["GA"] = ga_style
                
            enc_raw = getattr(self, '_enc_raw', 0)
            self.cards["ENC"].setText(f"{enc_raw}")
            enc_style = "color:#00ffff; font-size:12px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;"
            if self._cache_styles.get("ENC") != enc_style:
                self.cards["ENC"].setStyleSheet(enc_style)
                self._cache_styles["ENC"] = enc_style

            # Hiển thị dòng điện từng pha
            ia = getattr(self, '_ia_rms', 0.0)
            ib = getattr(self, '_ib_rms', 0.0)
            ic = getattr(self, '_ic_rms', 0.0)
            self.cards["Ia"].setText(f"{ia:.2f}A")
            self.cards["Ib"].setText(f"{ib:.2f}A")
            self.cards["Ic"].setText(f"{ic:.2f}A")
            self.cards["VBUS"].setText(f"{getattr(self, '_vbus', 0.0):.1f}V")
            self.cards["VSINH"].setText(f"{getattr(self, '_vsinh', 0.0):.1f}V")
            
            # Cập nhật ENCODER RAW main UI
            # self.lbl_enc_main.setText(f"{getattr(self, '_enc_raw', 0)}")
            
            # Active flag control for oscilloscope waves decay
            self.waveform._active = (self._throttle >= 5) or (disp_rpm > 5)
            self.current_waveform._active = self.waveform._active
            self.waveform.is_slow = (abs(disp_rpm) < 50)
            self.current_waveform.is_slow = (abs(disp_rpm) < 50)
            
            # Update Power diagnostics panel values
            i_cons = getattr(self, '_last_iq_filt', 0.0) * 1.414 if self._state != 0 and self._state != 5 else 0.0
            
            

        self.waveform.update()
        self.current_waveform.update()

    def _init_ui(self):
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        
        self.stack = QtWidgets.QStackedWidget()
        root.addWidget(self.stack)
        
        # PAGE 0: Educational / Diagnostic Dashboard
        self.diag_page = QtWidgets.QWidget()
        self._init_diag_ui(self.diag_page)
        self.stack.addWidget(self.diag_page)
        
        # PAGE 1: Settings
        self.settings_page = SettingsWidget()
        self.settings_page.setting_changed.connect(self._on_setting_changed)
        self.stack.addWidget(self.settings_page)
        
        # Sync loaded settings to system state
        for p in self.settings_page.params:
            self._on_setting_changed(p["key"], p["val"])
            
        
        self.stack.setCurrentIndex(0)
        
        self.shutdown_overlay = QtWidgets.QLabel(self)
        self.shutdown_overlay.setAlignment(QtCore.Qt.AlignCenter)
        self.shutdown_overlay.setStyleSheet("color: #ff3333; font-size: 400px; font-weight: bold; background-color: rgba(0, 0, 0, 220);")
        self.shutdown_overlay.hide()
        
        # Default Graph State: mở lên chỉ hiện PWM Sine
        self.waveform.show_pwm = True
        self.waveform.show_angle = False
        self.waveform.show()
        
        self.current_waveform.show_abc = True
        self.current_waveform.show_alphabeta = False
        self.current_waveform.show_dq = False
        self.current_waveform.show()
        self._relayout_scopes()
        
        # ── MASSIVE FAULT OVERLAY ───────────────────────────────────────
        self.fault_overlay = QtWidgets.QWidget(self)
        self.fault_overlay.setGeometry(0, 0, 800, 480)
        self.fault_overlay.setStyleSheet("background-color: rgba(0, 0, 0, 180);")
        self.fault_overlay.hide()
        
        overlay_layout = QtWidgets.QVBoxLayout(self.fault_overlay)
        overlay_layout.setAlignment(QtCore.Qt.AlignCenter)
        
        self.fault_box = QtWidgets.QFrame()
        self.fault_box.setFixedSize(600, 250)
        self.fault_box.setStyleSheet("""
            QFrame {
                background-color: rgba(40, 0, 0, 240);
                border: 3px solid #ff3333;
                border-radius: 15px;
            }
        """)
        
        box_layout = QtWidgets.QVBoxLayout(self.fault_box)
        box_layout.setAlignment(QtCore.Qt.AlignCenter)
        box_layout.setSpacing(20)
        
        self.fault_icon = QtWidgets.QLabel("⚠️")
        self.fault_icon.setAlignment(QtCore.Qt.AlignCenter)
        self.fault_icon.setStyleSheet("font-size: 60px; background: transparent; border: none;")
        
        self.fault_title = QtWidgets.QLabel("LỖI HỆ THỐNG")
        self.fault_title.setAlignment(QtCore.Qt.AlignCenter)
        self.fault_title.setStyleSheet("font-size: 28px; font-weight: bold; color: #ff3333; background: transparent; border: none; font-family: 'Inter', 'Segoe UI', sans-serif;")
        
        self.fault_desc = QtWidgets.QLabel("Chi tiết lỗi")
        self.fault_desc.setAlignment(QtCore.Qt.AlignCenter)
        self.fault_desc.setWordWrap(True)
        self.fault_desc.setStyleSheet("font-size: 18px; color: #ffffff; background: transparent; border: none; font-family: 'Inter', 'Segoe UI', sans-serif;")
        
        box_layout.addWidget(self.fault_icon)
        box_layout.addWidget(self.fault_title)
        box_layout.addWidget(self.fault_desc)
        
        overlay_layout.addWidget(self.fault_box)

    def _relayout_scopes(self):
        """Dynamically resize scope widgets: hidden one collapses to 0, visible one expands.
        
        IMPORTANT: Use isHidden() not isVisible().
        isVisible() returns False for ALL widgets before the parent window is shown,
        causing both to collapse incorrectly during __init__.
        isHidden() correctly reflects the widget's OWN explicit show/hide state.
        """
        MAXH = 16777215  # Qt QWIDGETSIZE_MAX — no limit
        w_vis = not self.waveform.isHidden()
        c_vis = not self.current_waveform.isHidden()
        
        if w_vis and c_vis:
            # Both shown — stretch proportional to subplot count
            w_count = sum([self.waveform.show_pwm, self.waveform.show_angle])
            c_count = sum([self.current_waveform.show_abc, self.current_waveform.show_alphabeta, self.current_waveform.show_dq])
            
            self.waveform.setMinimumHeight(0)
            self.waveform.setMaximumHeight(MAXH)
            self.current_waveform.setMinimumHeight(0)
            self.current_waveform.setMaximumHeight(MAXH)
            self._scope_layout.setStretch(0, w_count)
            self._scope_layout.setStretch(1, c_count)
        elif w_vis:
            # Only encoder/pwm — full height; hard-collapse current
            self.current_waveform.setMinimumHeight(0)
            self.current_waveform.setMaximumHeight(0)
            self.waveform.setMinimumHeight(0)
            self.waveform.setMaximumHeight(MAXH)
            self._scope_layout.setStretch(0, 1)
            self._scope_layout.setStretch(1, 0)
        elif c_vis:
            # Only current/αβ/dq — full height; hard-collapse encoder/pwm
            self.waveform.setMinimumHeight(0)
            self.waveform.setMaximumHeight(0)
            self.current_waveform.setMinimumHeight(0)
            self.current_waveform.setMaximumHeight(MAXH)
            self._scope_layout.setStretch(0, 0)
            self._scope_layout.setStretch(1, 0)
        else:
            # Nothing visible — collapse both
            self.waveform.setMinimumHeight(0)
            self.waveform.setMaximumHeight(0)
            self.current_waveform.setMinimumHeight(0)
            self.current_waveform.setMaximumHeight(0)
    def _save_setting(self, key, val):
        import json, os
        cfg_path = 'ev_settings.json'
        saved = {}
        if os.path.exists(cfg_path):
            try:
                with open(cfg_path, 'r') as f:
                    saved = json.load(f)
            except: pass
        saved[key] = val
        try:
            with open(cfg_path, 'w') as f:
                json.dump(saved, f)
        except: pass


    def _on_setting_changed(self, name, val):
        if name == "View":
            flags = val  # list of 5 bools
            show_pwm       = flags[0]
            show_enc       = flags[1]
            show_abc       = flags[2]
            show_alphabeta = flags[3]
            show_dq        = flags[4]
            
            # --- MOSFET/Power luôn ẩn, graph luôn chiếm full màn hình ---
            
            # Fallback: nếu tắt hết → vẫn hiện ABC mặc định
            if not any(flags):
                show_abc = True
            
            # Update WaveformWidget (PWM / Encoder)
            self.waveform.show_pwm = show_pwm
            self.waveform.show_angle = show_enc
            if show_pwm or show_enc:
                self.waveform.show()
            else:
                self.waveform.hide()
            
            # Update Current Graph Widget (ABC / Clarke / Park)
            self.current_waveform.show_abc = show_abc
            self.current_waveform.show_alphabeta = show_alphabeta
            self.current_waveform.show_dq = show_dq
            if show_abc or show_alphabeta or show_dq:
                self.current_waveform.hide() # Force hide
            else:
                self.current_waveform.hide()
            
            # Resize
            self._relayout_scopes()
            self.current_waveform.update()
            self.waveform.update()
                
        elif name == "MaxP":
            self.motor_power_w = float(val)
        elif name == "MaxI":
            self.overcurrent_limit_a = float(val)
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                self.uart.write_command(4, int(val))
        elif name == "V_Xa":
            self.v_xa = float(val)
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                if getattr(self, 'regen_mode', 'OFF') == "OFF":
                    self.uart.write_command(6, 255)
                else:
                    self.uart.write_command(6, int(val * 2.0))
        elif name == "V_RegenEn":
            self.v_regen_en = float(val)
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                if getattr(self, 'regen_mode', 'OFF') == "OFF":
                    self.uart.write_command(8, 255)
                else:
                    self.uart.write_command(8, int(val * 2.0))
        elif name == "PolePairs":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                self.uart.write_command(20, int(val))
            self._save_setting("PolePairs", val)
        elif name == "Kp_speed":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                kp = int(val * 10000.0)
                self.uart.write_command(21, (kp >> 8) & 0xFF)
                self.uart.write_command(22, kp & 0xFF)
            self._save_setting("Kp_speed", val)
        elif name == "Ki_speed":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                ki = int(val * 1000000.0)
                self.uart.write_command(23, (ki >> 8) & 0xFF)
                self.uart.write_command(24, ki & 0xFF)
            self._save_setting("Ki_speed", val)
        elif name == "RPM_max_eco":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                rpm = int(val)
                self.uart.write_command(25, (rpm >> 8) & 0xFF)
                self.uart.write_command(26, rpm & 0xFF)
            self._save_setting("RPM_max_eco", val)
        elif name == "RPM_max_normal":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                rpm = int(val)
                self.uart.write_command(27, (rpm >> 8) & 0xFF)
                self.uart.write_command(28, rpm & 0xFF)
            self._save_setting("RPM_max_normal", val)
        elif name == "RPM_max_sport":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                rpm = int(val)
                self.uart.write_command(29, (rpm >> 8) & 0xFF)
                self.uart.write_command(30, rpm & 0xFF)
            self._save_setting("RPM_max_sport", val)
        elif name == "CalibEncoder":
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                self.uart.write_command(10, 0)
                self.is_calibrating = True
                for i, p in enumerate(self.settings_page.params):
                    if p["key"] == "CalibEncoder":
                        self.settings_page.param_val_labels[i].setText("DANG DO...")
                        break
        elif name == "RegenMed":
            if self.regen_mode == "MED": self._set_regen_mode("MED", force_update=True)
        elif name == "RegenHigh":
            if self.regen_mode == "HIGH": self._set_regen_mode("HIGH", force_update=True)

    def _init_diag_ui(self, parent_widget):
        root = QtWidgets.QVBoxLayout(parent_widget)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        
        # --- HEADER PANEL ---
        hdr = QtWidgets.QWidget()
        hdr.setFixedHeight(30)
        hdr.setStyleSheet("""
            background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #11111f, stop:1 #09090f);
            border-bottom: 1px solid #222238;
        """)
        hl = QtWidgets.QHBoxLayout(hdr)
        hl.setContentsMargins(12, 0, 12, 0)
        
        hl.addStretch()
        self.control_mode = "DRIVE"
        self.lbl_control_mode = QtWidgets.QLabel("CHẾ ĐỘ LÁI (MODE)")
        self.lbl_control_mode.setStyleSheet("color:#39ff14; font-size:10px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
        hl.addWidget(self.lbl_control_mode)
        hl.addSpacing(20)
        self.lbl_st = QtWidgets.QLabel("OFFLINE")
        self.lbl_st.setStyleSheet("color:#F44; font-size:10px; font-weight:bold; border:none; background:transparent;")
        hl.addWidget(self.lbl_st)
        self.lbl_fps = QtWidgets.QLabel("0fps")
        self.lbl_fps.setStyleSheet("color:#555577; font-size:10px; margin-left:8px; border:none; background:transparent;")
        hl.addWidget(self.lbl_fps)
        root.addWidget(hdr)
        
        # --- MAIN BODY ---
        body = QtWidgets.QHBoxLayout()
        body.setContentsMargins(4, 4, 4, 4)
        body.setSpacing(4)
        
        # --- LEFT PANEL (Scope & Visualizer Stack) ---
        left_panel = QtWidgets.QVBoxLayout()
        left_panel.setSpacing(10)
        
        # Dual Scope Layout
        scope_layout = QtWidgets.QVBoxLayout()
        scope_layout.setContentsMargins(0, 0, 0, 0)
        scope_layout.setSpacing(10)
        
        self.waveform = WaveformWidget()
        self.waveform.is_current_mode = False
        self.waveform.setStyleSheet("border-radius: 6px; border: 1px solid #222238;")
        self.waveform.setSizePolicy(
            QtWidgets.QSizePolicy.Expanding,
            QtWidgets.QSizePolicy.Expanding
        )
        
        self.current_waveform = ThreePhaseCurrentGraphWidget()
        self.current_waveform.setStyleSheet("border-radius: 6px; border: 1px solid #222238;")
        self.current_waveform.setSizePolicy(
            QtWidgets.QSizePolicy.Expanding,
            QtWidgets.QSizePolicy.Expanding
        )
        
        self._scope_layout = scope_layout
        scope_layout.addWidget(self.waveform, 1)
        self.current_waveform.hide()
        left_panel.addLayout(scope_layout, 1)
        

        body.addLayout(left_panel, 1)
        
        # --- RIGHT SIDEBAR (KPI & Gauge) ---
        right_sidebar = QtWidgets.QWidget()
        right_sidebar.setFixedWidth(240)
        right_sidebar.setStyleSheet("""
            QWidget {
                background: #11111e;
                border-radius: 6px;
            }
        """)
        rl_sidebar = QtWidgets.QVBoxLayout(right_sidebar)
        rl_sidebar.setContentsMargins(8, 8, 8, 8)
        rl_sidebar.setSpacing(6)
        
        # Radial Tachometer Gauge
        self.gauge = RadialGauge(title="MOTOR SPEED (RPM)", max_val=3000)
        self.gauge.setFixedHeight(150)
        rl_sidebar.addWidget(self.gauge)
        
        # Large digital RPM display card
        rpm_card = QtWidgets.QFrame()
        rpm_card.setFixedHeight(45)
        rpm_card.setStyleSheet("background: #09090f; border-radius: 4px; border: 1px solid #1a1a2b;")
        rl_rpm = QtWidgets.QVBoxLayout(rpm_card)
        rl_rpm.setContentsMargins(2, 2, 2, 2)
        rl_rpm.setSpacing(0)
        
        self.lbl_rpm = QtWidgets.QLabel("0")
        self.lbl_rpm.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_rpm.setStyleSheet("color:#FFFFFF; font-size:20px; font-weight:bold; font-family:'Consolas', 'Monospace'; border:none; background:transparent;")
        self.lbl_rpm_sub = QtWidgets.QLabel("DIAGNOSTIC RPM")
        self.lbl_rpm_sub.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_rpm_sub.setStyleSheet("color:#555577; font-size:8px; font-weight:bold; border:none; background:transparent;")
        rl_rpm.addWidget(self.lbl_rpm)
        rl_rpm.addWidget(self.lbl_rpm_sub)
        rl_sidebar.addWidget(rpm_card)
        
        # Diagnostic Cards
        self.cards = {}
        kpi_list = [
            ("GA", "% GA", "#39ff14"),
            ("ENC", "ENCODER", "#00ffff"),
            ("Ia", "PHASE U (A)",  "#ff3c3c"),
            ("Ib", "PHASE V (A)",  "#00f0f0"),
            ("Ic", "PHASE W (A)",  "#ffdc00"),
            ("VBUS", "VBUS (V)", "#ff3366"),
            ("VSINH", "V_REGEN (V)", "#33ffaa"),
        ]
        
        for name, label, color in kpi_list:
            f = QtWidgets.QFrame()
            f.setFixedHeight(22)
            f.setStyleSheet("background:#09090f; border-radius:4px; border: 1px solid #1a1a2b;")
            h = QtWidgets.QHBoxLayout(f)
            h.setContentsMargins(8, 0, 8, 0)
            
            lt = QtWidgets.QLabel(label)
            lt.setStyleSheet("color:#666688; font-size:8px; font-weight:bold; border:none; background:transparent;")
            
            lv = QtWidgets.QLabel("--")
            lv.setStyleSheet(f"color:{color}; font-size:12px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
            lv.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            
            h.addWidget(lt)
            h.addWidget(lv, 1)
            rl_sidebar.addWidget(f)
            self.cards[name] = lv
            

        # --- DRIVE CONTROLS GROUP ---
        drive_box = QtWidgets.QGroupBox("DRIVE CONTROLS")
        drive_box.setStyleSheet("""
            QGroupBox {
                border: 1px solid #222238;
                border-radius: 6px;
                margin-top: 10px;
                font-size: 9px;
                font-weight: bold;
                color: #8888aa;
                font-family: 'Segoe UI', sans-serif;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px 0 4px;
            }
        """)
        drive_layout = QtWidgets.QVBoxLayout(drive_box)
        drive_layout.setContentsMargins(6, 12, 6, 6)
        drive_layout.setSpacing(8)
        
        # Row 1: Gear shifting buttons (R, N, D)
        gear_label = QtWidgets.QLabel("GEAR SHIFT")
        gear_label.setStyleSheet("color: #555577; font-size: 8px; font-weight: bold; border: none; background: transparent;")
        drive_layout.addWidget(gear_label)
        
        gear_btn_layout = QtWidgets.QHBoxLayout()
        gear_btn_layout.setSpacing(4)
        
        self.btn_off = QtWidgets.QPushButton("OFF")
        self.btn_r = QtWidgets.QPushButton("R")
        self.btn_n = QtWidgets.QPushButton("N")
        self.btn_d = QtWidgets.QPushButton("D")
          
        for btn in (self.btn_off, self.btn_r, self.btn_n, self.btn_d):
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            gear_btn_layout.addWidget(btn)
            
        drive_layout.addLayout(gear_btn_layout)
        
        # Row 2: Drive mode buttons (ECO, NORMAL, SPORT)
        mode_label = QtWidgets.QLabel("DRIVE MODE")
        mode_label.setStyleSheet("color: #555577; font-size: 8px; font-weight: bold; border: none; background: transparent;")
        drive_layout.addWidget(mode_label)
        
        mode_btn_layout = QtWidgets.QHBoxLayout()
        mode_btn_layout.setSpacing(4)
        
        self.btn_eco = QtWidgets.QPushButton("ECO")
        self.btn_norm = QtWidgets.QPushButton("NORMAL")
        self.btn_sport = QtWidgets.QPushButton("SPORT")
        
        for btn in (self.btn_eco, self.btn_norm, self.btn_sport):
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            mode_btn_layout.addWidget(btn)
            
        drive_layout.addLayout(mode_btn_layout)
        
        # Connect buttons
        self.btn_off.clicked.connect(lambda: self._set_direction("OFF"))
        self.btn_r.clicked.connect(lambda: self._set_direction("R"))
        self.btn_n.clicked.connect(lambda: self._set_direction("N"))
        self.btn_d.clicked.connect(lambda: self._set_direction("D"))
        
        self.btn_eco.clicked.connect(lambda: self._set_drive_mode("ECO"))
        self.btn_norm.clicked.connect(lambda: self._set_drive_mode("NORMAL"))
        self.btn_sport.clicked.connect(lambda: self._set_drive_mode("SPORT"))
        
        # Row 3: Regeneration mode buttons (OFF, LOW, MED, HIGH)
        regen_label = QtWidgets.QLabel("REGENERATION")
        regen_label.setStyleSheet("color: #555577; font-size: 8px; font-weight: bold; border: none; background: transparent;")
        drive_layout.addWidget(regen_label)
        
        regen_btn_layout = QtWidgets.QHBoxLayout()
        regen_btn_layout.setSpacing(4)
        
        self.btn_regen_off = QtWidgets.QPushButton("OFF")
        self.btn_regen_on = QtWidgets.QPushButton("ON")
        for btn in (self.btn_regen_off, self.btn_regen_on):
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            regen_btn_layout.addWidget(btn)
        drive_layout.addLayout(regen_btn_layout)
        self.btn_regen_off.clicked.connect(lambda: self._set_regen_mode("OFF"))
        self.btn_regen_on.clicked.connect(lambda: self._set_regen_mode("ON"))
        
        # Row 3: Encoder Status
        # enc_label = QtWidgets.QLabel("ENCODER RAW (MT6826S)")
        # enc_label.setStyleSheet("color: #555577; font-size: 8px; font-weight: bold; border: none; background: transparent;")
        # drive_layout.addWidget(enc_label)
        
        # self.lbl_enc_main = QtWidgets.QLabel("0")
        # self.lbl_enc_main.setAlignment(QtCore.Qt.AlignCenter)
        # self.lbl_enc_main.setStyleSheet("""
        # color:#ffaa00; font-size:18px; font-weight:bold; font-family:'Consolas';
        # border:1px solid #aa6600; border-radius:4px;
        # background:#110a00; padding:6px;
        # """)
        # drive_layout.addWidget(self.lbl_enc_main)
        
        rl_sidebar.addWidget(drive_box)

        # --- 6 MOSFET STATUS ---
        mosfet_box = QtWidgets.QGroupBox("MOSFET STATUS")
        mosfet_box.setStyleSheet("""
            QGroupBox {
                border: 1px solid #222238;
                border-radius: 6px;
                margin-top: 10px;
                font-size: 9px;
                font-weight: bold;
                color: #555577;
                font-family: 'Segoe UI', sans-serif;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px 0 4px;
            }
        """)
        mosfet_layout = QtWidgets.QVBoxLayout(mosfet_box)
        mosfet_layout.setContentsMargins(4, 14, 4, 4)
        
        self.mosfet = MosfetStatusWidget()
        self.mosfet.setMinimumHeight(120)
        self.mosfet.setStyleSheet("border-radius: 4px; background: #0c0c16;")
        mosfet_layout.addWidget(self.mosfet)
        
        rl_sidebar.addWidget(mosfet_box)
        
        # --- POWER METERS ---
        # self.power_panel = PowerMeterPanel()
        # rl_sidebar.addWidget(self.power_panel)
        
        body.addWidget(right_sidebar)
        root.addLayout(body, 1)

    def _set_direction(self, direction):
        if not getattr(self, '_is_online', True): return
        if self.direction != direction:
            self.direction = direction
            self._update_direction_ui()
            self._send_drive_command()
            
    def _set_drive_mode(self, mode):
        if not getattr(self, '_is_online', True): return
        if self.drive_mode != mode:
            self.drive_mode = mode
            self._update_drive_mode_ui()
            self._send_drive_command()

    def _send_drive_command(self):
        mode_map = {"ECO": 0, "NORMAL": 1, "SPORT": 2}
        gear_map = {"R": 0, "N": 1, "D": 2, "OFF": 1}
        mode_val = mode_map.get(self.drive_mode, 1)
        gear_val = gear_map.get(self.direction, 1)
        if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
            self.uart.write_command(1, mode_val)
            self.uart.write_command(2, gear_val)
            throttle = getattr(self, 'throttle_val', 0)
            if getattr(self, '_oc_triggered', False):
                throttle = 0  # Cắt ga hoàn toàn khi đang bị lỗi quá dòng
            self.uart.write_command(3, throttle)
            
    def _on_throttle_change(self, val):
        self.throttle_val = val
        if val == 0 and getattr(self, '_oc_triggered', False):
            self._oc_triggered = False  # Xóa lỗi quá dòng khi người dùng nhả hết ga
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                self.uart.write_command(7, 0)  # Gửi lệnh xóa lỗi trên STM32 (CMD=7)
        self._send_drive_command()

    def _update_direction_ui(self):
        style_inactive = """
            QPushButton {
                background-color: #09090f; color: #555577;
                border: 1px solid #1a1a2b; border-radius: 4px;
                font-size: 10px; font-weight: bold; padding: 5px;
            }
            QPushButton:hover { background-color: #16162a; color: #8888aa; border-color: #353550; }
        """
        self.btn_off.setStyleSheet(style_inactive)
        self.btn_r.setStyleSheet(style_inactive)
        self.btn_n.setStyleSheet(style_inactive)
        self.btn_d.setStyleSheet(style_inactive)
          
        if self.direction == "OFF":
            self.btn_off.setStyleSheet("""
                QPushButton {
                    background-color: #3a0a0a; color: #ff5050;
                    border: 1.5px solid #ff5050; border-radius: 4px;
                    font-size: 10px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.direction == "R":
            self.btn_r.setStyleSheet("""
                QPushButton {
                    background-color: #2c0a10; color: #ff3050;
                    border: 1.5px solid #ff3050; border-radius: 4px;
                    font-size: 10px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.direction == "N":
            self.btn_n.setStyleSheet("""
                QPushButton {
                    background-color: #2a2a0a; color: #ffff33;
                    border: 1.5px solid #ffff33; border-radius: 4px;
                    font-size: 10px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.direction == "D":
            self.btn_d.setStyleSheet("""
                QPushButton {
                    background-color: #0c2c0e; color: #39ff14;
                    border: 1.5px solid #39ff14; border-radius: 4px;
                    font-size: 10px; font-weight: bold; padding: 5px;
                }
            """)

    def _update_drive_mode_ui(self):
        style_inactive = """
            QPushButton {
                background-color: #09090f; color: #555577;
                border: 1px solid #1a1a2b; border-radius: 4px;
                font-size: 9px; font-weight: bold; padding: 5px;
            }
            QPushButton:hover { background-color: #16162a; color: #8888aa; border-color: #353550; }
        """
        self.btn_eco.setStyleSheet(style_inactive)
        self.btn_norm.setStyleSheet(style_inactive)
        self.btn_sport.setStyleSheet(style_inactive)
        
        if self.drive_mode == "ECO":
            self.btn_eco.setStyleSheet("""
                QPushButton {
                    background-color: #0c2c0e; color: #39ff14;
                    border: 1.5px solid #39ff14; border-radius: 4px;
                    font-size: 9px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.drive_mode == "NORMAL":
            self.btn_norm.setStyleSheet("""
                QPushButton {
                    background-color: #0a242c; color: #00e5ff;
                    border: 1.5px solid #00e5ff; border-radius: 4px;
                    font-size: 9px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.drive_mode == "SPORT":
            self.btn_sport.setStyleSheet("""
                QPushButton {
                    background-color: #20082a; color: #c850ff;
                    border: 1.5px solid #c850ff; border-radius: 4px;
                    font-size: 9px; font-weight: bold; padding: 5px;
                }
            """)

    def _set_regen_mode(self, mode, force_update=False):
        if not getattr(self, '_is_online', True): return
        if self.regen_mode != mode or force_update:
            self.regen_mode = mode
            self._update_regen_mode_ui()
            if hasattr(self, 'uart') and hasattr(self.uart, 'write_command'):
                val = {"OFF": 0, "ON": 5}.get(mode, 0)
                # Ensure it doesn't exceed MaxRegenI
                max_regen = 15
                if val > max_regen: val = max_regen
                self.uart.write_command(5, val)
                
                # B?o v? ch?c ch?n không b?t PC13 ho?c t?i gi? n?u t?t REGEN
                v_regen = getattr(self, 'v_regen_en', 14.0)
                v_xa = getattr(self, 'v_xa', 15.0)
                if mode == "OFF":
                    self.uart.write_command(8, 255)
                    self.uart.write_command(6, 255)
                else:
                    self.uart.write_command(8, int(v_regen * 2.0))
                    self.uart.write_command(6, int(v_xa * 2.0))

    def _update_regen_mode_ui(self):
        style_inactive = """
            QPushButton {
                background-color: #09090f; color: #555577;
                border: 1px solid #1a1a2b; border-radius: 4px;
                font-size: 9px; font-weight: bold; padding: 5px;
            }
            QPushButton:hover { background-color: #16162a; color: #8888aa; border-color: #353550; }
        """
        self.btn_regen_off.setStyleSheet(style_inactive)
        self.btn_regen_on.setStyleSheet(style_inactive)
        
        style_active = """
            QPushButton {
                background-color: #0a1f2c; color: #00bfff;
                border: 1.5px solid #00bfff; border-radius: 4px;
                font-size: 9px; font-weight: bold; padding: 5px;
            }
        """
        if self.regen_mode == "OFF":
            self.btn_regen_off.setStyleSheet("""
                QPushButton {
                    background-color: #2c0a0a; color: #ff4040;
                    border: 1.5px solid #ff4040; border-radius: 4px;
                    font-size: 9px; font-weight: bold; padding: 5px;
                }
            """)
        elif self.regen_mode == "ON":
            self.btn_regen_on.setStyleSheet(style_active)

    def _start_dual_press_timer(self):
        """Poll cả 2 is_pressed mỗi 50ms. Chỉ trigger khi cả 2 giữ liên tục >= 0.8s."""
        self._dual_press_start = None     # thời điểm bắt đầu cả 2 cùng giữ
        self._dual_press_fired = False    # đã trigger 1 lần, chờ nhả ra mới reset
        self._dual_timer = QtCore.QTimer(self)
        self._dual_timer.setInterval(50)
        self._dual_timer.timeout.connect(self._poll_dual_press)
        self._dual_timer.start()

    def _poll_dual_press(self):
        enc1_down = getattr(self.encoder,  'is_pressed', False)
        enc2_down = getattr(self.encoder2, 'is_pressed', False)
        
        if enc1_down and enc2_down:
            if self._dual_press_start is None:
                self._dual_press_start = time.time()
                self._2s_fired = False
                self._5s_fired = False
            else:
                elapsed = time.time() - self._dual_press_start
                
                if self.stack.currentIndex() == 0:
                    # ── Màn hình chính ──────────────────────────────────────
                    # 2s: bật/tắt chế độ điều khiển lái bằng EC11
                    if elapsed >= 2.0 and not getattr(self, '_2s_fired', False):
                        self._2s_fired = True
                        if getattr(self, 'control_mode', 'DRIVE') == "GRAPH":
                            self.control_mode = "DRIVE"
                            self.lbl_control_mode.setText("CHẾ ĐỘ LÁI (MODE)")
                            self.lbl_control_mode.setStyleSheet("color:#39ff14; font-size:10px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
                        else:
                            self.control_mode = "GRAPH"
                            self.lbl_control_mode.setText("CHẾ ĐỘ BIỂU ĐỒ")
                            self.lbl_control_mode.setStyleSheet("color:#00ffff; font-size:10px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
                    # 5s: vào Settings
                    if elapsed >= 5.0 and not getattr(self, '_5s_fired', False):
                        self._5s_fired = True
                        self.stack.setCurrentIndex(1)
                        
                elif self.stack.currentIndex() == 1:
                    # ── Trong Settings ──────────────────────────────────────
                    # 3s: lưu & thoát về màn hình chính
                    if elapsed >= 3.0 and not getattr(self, '_5s_fired', False):
                        self._5s_fired = True
                        self.stack.setCurrentIndex(0)
                        self.control_mode = "GRAPH"
        else:
            self._dual_press_start = None
            self._2s_fired = False
            self._5s_fired = False

    def _on_enc1_very_long_pressed(self):
        if getattr(self, '_2s_fired', False) or getattr(self, '_5s_fired', False): return
        if self.stack.currentIndex() == 0 and getattr(self, 'direction', '') == "OFF":
            import os
            self.lbl_control_mode.setText("SHUTTING DOWN...")
            self.lbl_control_mode.setStyleSheet("color:#ff0000; font-size:14px; font-weight:bold;")
            self.repaint()
            os.system("sudo shutdown -h now")

    def _on_enc1_long_pressed(self):
        # Dual press duoc xu ly boi _poll_dual_press roi, day chi lam khi single
        if getattr(self, '_2s_fired', False) or getattr(self, '_5s_fired', False): return
        if self.stack.currentIndex() == 0:
            self._reset_zoom()
            
    def _on_enc2_long_pressed(self):
        if getattr(self, '_2s_fired', False) or getattr(self, '_5s_fired', False): return
        if self.stack.currentIndex() == 0:
            self._reset_offset()
        elif self.stack.currentIndex() == 1:
            p = self.settings_page.params[self.settings_page.param_idx]
            if p["key"] == "CalibEncoder":
                self._on_setting_changed("CalibEncoder", 0)

    def _on_enc1_pressed(self):
        if self.stack.currentIndex() == 0:
            if getattr(self, 'control_mode', 'GRAPH') == "DRIVE":
                pass
            else:
                self._toggle_zoom_axis()
        elif self.stack.currentIndex() == 1:
            self.settings_page.toggle_current_view()

    def _on_enc2_pressed(self):
        if self.stack.currentIndex() == 0:
            if getattr(self, 'control_mode', 'DRIVE') == "DRIVE":
                current_sel = getattr(self, 'ec2_drive_sel', 'MODE')
                self.ec2_drive_sel = "REGEN" if current_sel == "MODE" else "MODE"
                
                if self.ec2_drive_sel == "MODE":
                    self.lbl_control_mode.setText("CHẾ ĐỘ LÁI (MODE)")
                    self.lbl_control_mode.setStyleSheet("color:#39ff14; font-size:10px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
                else:
                    self.lbl_control_mode.setText("CHẾ ĐỘ LÁI (REGEN)")
                    self.lbl_control_mode.setStyleSheet("color:#00bfff; font-size:10px; font-weight:bold; font-family:'Consolas'; border:none; background:transparent;")
            else:
                self._toggle_offset_channel()
        elif self.stack.currentIndex() == 1:
            self.settings_page.toggle_param_edit()
            
    def _on_enc1_rotate(self, direction):
        if self.stack.currentIndex() == 0:
            if getattr(self, 'control_mode', 'GRAPH') == "DRIVE":
                gears = ["OFF", "R", "N", "D"]
                idx = gears.index(self.direction)
                idx = max(0, min(3, idx + direction))
                self._set_direction(gears[idx])
            else:
                self._on_encoder_rotate(direction)
        elif self.stack.currentIndex() == 1:
            self.settings_page.nav_view(direction)
            
    def _on_enc2_rotate(self, direction):
        if self.stack.currentIndex() == 0:
            if getattr(self, 'control_mode', 'GRAPH') == "DRIVE":
                if getattr(self, 'ec2_drive_sel', 'MODE') == "MODE":
                    modes = ["ECO", "NORMAL", "SPORT"]
                    idx = modes.index(self.drive_mode)
                    idx = max(0, min(2, idx + direction))
                    self._set_drive_mode(modes[idx])
                else:
                    regens = ["OFF", "ON"]
                    idx = regens.index(getattr(self, 'regen_mode', 'OFF'))
                    idx = max(0, min(1, idx + direction))
                    self._set_regen_mode(regens[idx])
            else:
                self._on_encoder2_rotate(direction)
        elif self.stack.currentIndex() == 1:
            self.settings_page.nav_param(direction)

    def _toggle_zoom_axis(self):
        val = "Y" if self.waveform._zoom_axis == "X" else "X"
        self.waveform._zoom_axis = val
        self.current_waveform._zoom_axis = val
        self.waveform.update()
        self.current_waveform.update()

    def _reset_zoom(self):
        self.waveform._zoom_x_samples = 200
        self.waveform._zoom_y = 1.0
        self.current_waveform._zoom_x_samples = 200
        self.current_waveform._zoom_y = 1.0
        self.waveform.update()
        self.current_waveform.update()

    def _on_encoder_rotate(self, direction):
        if self.waveform._zoom_axis == "X":
            val = max(40, min(1000, self.waveform._zoom_x_samples - (direction * 10)))
            self.waveform._zoom_x_samples = val
            self.current_waveform._zoom_x_samples = val
        else:
            val = max(0.1, min(10.0, self.waveform._zoom_y + (direction * 0.1)))
            self.waveform._zoom_y = val
            self.current_waveform._zoom_y = val
        self.waveform.update()
        self.current_waveform.update()

    def _toggle_offset_channel(self):
        channels = ["A", "B", "C"]
        idx = channels.index(self.waveform._ec2_channel)
        val = channels[(idx + 1) % 3]
        self.waveform._ec2_channel = val
        self.current_waveform._ec2_channel = val
        self.waveform.update()
        self.current_waveform.update()

    def _reset_offset(self):
        self.waveform._offset_a = 0.0
        self.waveform._offset_b = 0.0
        self.waveform._offset_c = 0.0
        self.current_waveform._offset_a = 0.0
        self.current_waveform._offset_b = 0.0
        self.current_waveform._offset_c = 0.0
        self.waveform.update()
        self.current_waveform.update()

    def _on_encoder2_rotate(self, direction):
        import time
        now = time.time()
        dt = now - getattr(self, '_last_enc2_time', 0)
        self._last_enc2_time = now
        
        if dt < 0.05:
            step = direction * 30.0
        elif dt < 0.15:
            step = direction * 15.0
        else:
            step = direction * 5.0
            
        max_offset = self.waveform.height()
        
        if self.waveform._ec2_channel == "A":
            val = max(-max_offset, min(max_offset, self.waveform._offset_a + step))
            self.waveform._offset_a = val
            self.current_waveform._offset_a = val
        elif self.waveform._ec2_channel == "B":
            val = max(-max_offset, min(max_offset, self.waveform._offset_b + step))
            self.waveform._offset_b = val
            self.current_waveform._offset_b = val
        elif self.waveform._ec2_channel == "C":
            val = max(-max_offset, min(max_offset, self.waveform._offset_c + step))
            self.waveform._offset_c = val
            self.current_waveform._offset_c = val
            
        self.waveform.update()
        self.current_waveform.update()

    def _toggle_raw(self, state):
        self.waveform.raw_mode = (state == QtCore.Qt.Checked)
        self.current_waveform.raw_mode = (state == QtCore.Qt.Checked)

