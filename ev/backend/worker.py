import multiprocessing
import numpy as np
import time
from backend import dsp_utils

class DSPWorker(multiprocessing.Process):
    def __init__(self, task_queue, result_queue):
        super().__init__()
        self.task_queue = task_queue
        self.result_queue = result_queue
        self.daemon = True # Kill when main process exits
        self.running = True

    def run(self):
        while self.running:
            try:
                # Wait for new data (Non-blocking or short timeout)
                # raw data: (a, b, c, sample_rate, ADC_SCALE, CHANNEL_GAINS)
                task = self.task_queue.get() 
                
                if task is None: # Sentinel to stop
                    break
                    
                a, b, c, sr, scale, gains = task
                
                # --- HEAVY MATH HERE (Core #2/3) ---
                
                # 1. Filter for Stats (Smooth)
                # Note: We do NOT use this for visualization (Vis is done in Main Thread for responsiveness or simple LPF)
                # Actually, main thread wants smooth Vis too. 
                # Let's do the HEAVY calculation for Stats here.
                
                # We can also do the LPF for display here if we pass it back?
                # However, passing large arrays back via Queue might be slow (Pickle overhead).
                # Optimization Strategy:
                # - Main Thread: Do simple Viz LPF (fast numpy)
                # - Worker Thread: Do complex Stats (FFT, RMS, Frequency Search) which is slow.
                
                # Apply Gains
                a_scaled = a * scale * gains[0]
                b_scaled = b * scale * gains[1]
                c_scaled = c * scale * gains[2]

                # Filter for Stats (Clean Sine)
                # FIX: Remove double filtering. dsp_utils.stats_sine now handles filtering internally.
                # ac = dsp_utils.low_pass_filter(a_scaled, window_size=20)
                # bc = dsp_utils.low_pass_filter(b_scaled, window_size=20)
                # cc = dsp_utils.low_pass_filter(c_scaled, window_size=20)
                ac, bc, cc = a_scaled, b_scaled, c_scaled
                
                # Calculate Stats (Heavy FFT)
                v1, f1, d1 = dsp_utils.stats_sine(ac, sr)
                v2, f2, d2 = dsp_utils.stats_sine(bc, sr)
                v3, f3, d3 = dsp_utils.stats_sine(cc, sr)
                
                # Phase Shift
                ph12 = dsp_utils.calc_phase_shift(ac, bc, f1, sr)
                ph23 = dsp_utils.calc_phase_shift(bc, cc, f1, sr) # Approx using f1
                # ph31 = dsp_utils.calc_phase_shift(cc, ac, f1, sr)
                
                # Power Calc
                # U_rms average
                u_avg = (v1 + v2 + v3) / 3.0
                # Current (Assuming some scaling, simplified here)
                # For now just passing back the V_rms as "U"
                
                # Send results back
                results = {
                   "stats_a": (v1, f1, d1),
                   "stats_b": (v2, f2, d2),
                   "stats_c": (v3, f3, d3),
                   "phase": (ph12, ph23),
                   "u_rms": u_avg
                }
                
                self.result_queue.put(results)
                
            except Exception as e:
                print(f"DSP Worker Error: {e}")
                time.sleep(0.1)
