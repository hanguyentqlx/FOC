# -*- coding: utf-8 -*-
import sys
import warnings
from PyQt5 import QtCore, QtWidgets, QtGui

warnings.filterwarnings("ignore", category=RuntimeWarning)

from frontend.main_window import FOCDashboard

class SplashScreen(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        # Set Frameless and OnTop
        self.setWindowFlags(QtCore.Qt.FramelessWindowHint | QtCore.Qt.WindowStaysOnTopHint | QtCore.Qt.SplashScreen)
        self.setStyleSheet("background-color: #050505; border: 1px solid #1a1a1a;")
        
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(50, 100, 50, 40)
        
        # App Title
        title = QtWidgets.QLabel("FOC Lab")
        title.setStyleSheet("color: #00e5ff; font-family: 'Consolas'; font-size: 50px; font-weight: bold; letter-spacing: 6px;")
        title.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(title)
        
        subtitle = QtWidgets.QLabel("MÔ HÌNH MCU XE ĐIỆN")
        subtitle.setStyleSheet("color: #555577; font-family: 'Consolas'; font-size: 16px; letter-spacing: 3px;")
        subtitle.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(subtitle)
        
        layout.addStretch()
        
        # Loading status
        self.lbl_status = QtWidgets.QLabel("Initializing system core...")
        self.lbl_status.setStyleSheet("color: #7777aa; font-family: 'Consolas'; font-size: 11px; letter-spacing: 1px;")
        self.lbl_status.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(self.lbl_status)
        
        # Progress Bar Layout
        prog_lay = QtWidgets.QHBoxLayout()
        prog_lay.setContentsMargins(150, 5, 150, 5)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setFixedHeight(2)
        self.progress.setTextVisible(False)
        self.progress.setStyleSheet("""
            QProgressBar { background-color: #111111; border: none; }
            QProgressBar::chunk { background-color: #00e5ff; }
        """)
        prog_lay.addWidget(self.progress)
        layout.addLayout(prog_lay)
        
        layout.addSpacing(40)
        
        # Copyright
        copyright = QtWidgets.QLabel("© 2026 VŨ TRƯỜNG THI • ALL RIGHTS RESERVED")
        copyright.setStyleSheet("color: #444455; font-family: 'Consolas'; font-size: 10px; letter-spacing: 2px;")
        copyright.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(copyright)
        
        self.val = 0
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_progress)
        
    def start_loading(self):
        self.timer.start(25) # 25ms * 100 = 2.5s
        
    def update_progress(self):
        self.val += 1
        self.progress.setValue(self.val)
        
        if self.val == 25:
            self.lbl_status.setText("Connecting to UART Bridge...")
        elif self.val == 55:
            self.lbl_status.setText("Loading Graphic Modules...")
        elif self.val == 85:
            self.lbl_status.setText("System Ready.")
            
        if self.val >= 100:
            self.timer.stop()


class AppLoader(QtCore.QObject):
    def __init__(self, splash, app):
        super().__init__()
        self.splash = splash
        self.app = app
        self.ui = None
        
        self.splash.start_loading()
        QtCore.QTimer.singleShot(2600, self.launch_main)
        
    def launch_main(self):
        print("Opening FOC Dashboard...")
        self.ui = FOCDashboard()
        self.ui.showMaximized()
        if sys.platform.startswith('linux'):
            # Wayland requires deferred fullscreen, fallback to maximized if it fails
            QtCore.QTimer.singleShot(100, self.ui.showFullScreen)
            
        self.splash.close()


def main():
    if hasattr(QtCore.Qt, 'AA_EnableHighDpiScaling'):
        QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    
    app = QtWidgets.QApplication(sys.argv)
    
    splash = SplashScreen()
    splash.showMaximized()
    if sys.platform.startswith('linux'):
        QtCore.QTimer.singleShot(50, splash.showFullScreen)
        
    loader = AppLoader(splash, app) # Keep reference alive
    
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()
