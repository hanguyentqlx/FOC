# backend/hardware_input.py
import threading
import time
from PyQt5 import QtCore

try:
    import RPi.GPIO as GPIO
except Exception:
    GPIO = None

class EncoderControl(QtCore.QObject):
    rotate = QtCore.pyqtSignal(int)
    pressed = QtCore.pyqtSignal()
    long_pressed = QtCore.pyqtSignal()
    very_long_pressed = QtCore.pyqtSignal()
    
    def __init__(self, clk, dt, sw, parent=None):
        super().__init__(parent)
        self.pins = (clk, dt, sw)
        self.enabled = False
        
        if GPIO:
            try:
                GPIO.setmode(GPIO.BCM)
                GPIO.setup(clk, GPIO.IN, pull_up_down=GPIO.PUD_UP)
                GPIO.setup(dt, GPIO.IN, pull_up_down=GPIO.PUD_UP)
                GPIO.setup(sw, GPIO.IN, pull_up_down=GPIO.PUD_UP)
                self.enabled = True
                self.run = True
                threading.Thread(target=self._loop, daemon=True).start()
            except Exception as e:
                print(f"GPIO Error: {e}")

    def _loop(self):
        c, d, s = self.pins
        pc, ps = GPIO.input(c), GPIO.input(s)
        
        down_time = 0.0
        long_press_emitted = False
        self.is_pressed = (ps == 0)
        
        while self.run:
            nc = GPIO.input(c)
            if nc != pc:
                if nc == 1: self.rotate.emit(1 if GPIO.input(d) != nc else -1)
                pc = nc
                
            ns = GPIO.input(s)
            self.is_pressed = (ns == 0)
            
            if ns == 0 and ps == 1:
                down_time = time.time()
                long_press_emitted = False
                self.very_long_press_emitted = False
            elif ns == 0 and ps == 0:
                if not getattr(self, "very_long_press_emitted", False) and (time.time() - down_time) > 5.0:
                    self.very_long_pressed.emit()
                    self.very_long_press_emitted = True
                elif not long_press_emitted and (time.time() - down_time) > 0.8:
                    self.long_pressed.emit()
                    long_press_emitted = True
            elif ns == 1 and ps == 0:
                if not long_press_emitted:
                    self.pressed.emit()
            ps = ns
            time.sleep(0.001)
    
    def cleanup(self):
        if self.enabled: 
            self.run = False
            try: GPIO.cleanup(list(self.pins))
            except: pass
