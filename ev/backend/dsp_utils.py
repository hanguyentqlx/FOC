# backend/dsp_utils.py
import numpy as np

def smooth(y, box_pts):
    """Lọc trung bình trượt"""
    if len(y) < box_pts: return y
    box = np.ones(box_pts)/box_pts
    return np.convolve(y, box, mode='same')

def find_robust_edges(y, win_size=20):
    """
    Tìm cạnh lên (Rising Edge) sử dụng Hysteresis (Schmitt Trigger)
    để chống rung điểm 0.
    """
    # 1. Smooth again heavily for detection (Optional, input likely already smoothed)
    # s = smooth(y, win_size) 
    s = y 
    
    # 2. Determine Hysteresis Band
    v_min, v_max = np.min(s), np.max(s)
    mid = (v_min + v_max) * 0.5
    v_pp = v_max - v_min
    if v_pp < 0.01: return np.array([]) # Too weak
    
    # Threshold 30% (Increased from 10% to Ignore Ripple)
    upper = mid + 0.3 * v_pp
    lower = mid - 0.3 * v_pp
    
    edges = []
    armed = False # True if we are below 'lower'
    
    for i in range(len(s)):
        val = s[i]
        if val < lower:
            armed = True
        elif val > mid and armed:
            # We crossed zero (or mid) coming from below lower threshold
            edges.append(i)
            armed = False # Disarm until we go low again
    
    return np.array(edges)

def find_spwm_trigger_lock(y_raw):
    """
    THUẬT TOÁN "SNAP TO EDGE" CHO SPWM
    1. Tìm điểm pha 0 trên sóng lọc (Smooth).
    2. Quay lại dữ liệu gốc (Raw) tìm cạnh lên gần nhất.
    """
    n = y_raw.size
    if n < 2000: return -1

    # --- BƯỚC 1: ĐỊNH VỊ THÔ (COARSE SEARCH) ---
    # Lọc mạnh (Window 200) để lấy sóng Sin bao
    window_size = 200
    y_smooth = smooth(y_raw, window_size)

    y_min = np.min(y_smooth)
    y_max = np.max(y_smooth)
    
    # Nếu không phải SPWM (biên độ bao quá nhỏ), fallback về trigger thường
    if (y_max - y_min) < 0.2: 
        return apply_software_trigger_simple(y_raw)

    mid = (y_min + y_max) * 0.5
    
    # Tìm điểm cắt lên của sóng Sin (Envelope Zero-Crossing)
    # Chọn điểm nằm ở khoảng 1/3 mảng để an toàn
    search_start = n // 3
    search_end = n - 1000
    
    # Quét trên sóng mượt
    candidates = np.where((y_smooth[search_start:search_end] < mid) & 
                          (y_smooth[search_start+1:search_end+1] >= mid))[0]
    
    if len(candidates) == 0: return -1
    
    # Đây là vị trí trên sóng mượt (bị trễ pha)
    smooth_idx = candidates[0] + search_start
    
    # --- BƯỚC 2: BÙ TRỄ (REWIND) ---
    # Bộ lọc trễ khoảng 1/2 window. Ta lùi lại về quá khứ.
    approx_raw_idx = smooth_idx - (window_size // 2)
    
    # --- BƯỚC 3: BẮT DÍNH CẠNH (FINE SNAP) ---
    # Bây giờ ta tìm trong dữ liệu GỐC (y_raw) xung quanh điểm approx_raw_idx
    # để tìm một sườn lên (Rising Edge) thật sự của xung PWM.
    
    # Vùng tìm kiếm: +/- 50 mẫu quanh điểm dự đoán
    scan_start = max(0, approx_raw_idx - 50)
    scan_end = min(n - 1, approx_raw_idx + 100)
    
    region = y_raw[scan_start : scan_end]
    if region.size < 2: return -1
    
    # Ngưỡng trigger cục bộ cho xung PWM (Mid của vùng này)
    local_mid = (np.min(region) + np.max(region)) * 0.5
    
    # Tìm sườn lên trong vùng nhỏ này
    local_edges = np.where((region[:-1] < local_mid) & (region[1:] >= local_mid))[0]
    
    if len(local_edges) > 0:
        # Lấy sườn lên đầu tiên tìm thấy trong vùng này
        # Đây chính là cạnh của xung PWM thật
        final_idx = scan_start + local_edges[0]
        return final_idx
        
    # Nếu không tìm thấy cạnh nào (vùng đó duty = 0% hoặc 100%), dùng tạm điểm ước lượng
    return max(0, approx_raw_idx)

def apply_software_trigger_simple(y_data):
    """Trigger dự phòng cho sóng thường"""
    if y_data.size < 10: return 0
    mid = np.mean(y_data)
    candidates = np.where((y_data[:-1] <= mid) & (y_data[1:] > mid))[0]
    if len(candidates) > 0: return candidates[0]
    return 0

def stats_pwm(x, fs):
    if x.size < 10: return 0.0, 0.0, 0.0
    vmin, vmax = float(x.min()), float(x.max())
    vpp = vmax - vmin
    if v_pp < 0.01: return np.array([]) # Too weak
    mid = (vmin + vmax) * 0.5
    hi = x > mid
    edges = np.where(np.diff(hi.astype(int)) == 1)[0]
    freq = 0.0
    if edges.size >= 2:
        diffs = np.diff(edges)
        
        # Lọc nhiễu tần số cao (ví dụ bỏ qua các xung của sóng mang PWM 125kHz)
        # Giả sử tần số động cơ < 50kHz. Sóng mang > 100kHz.
        # min_samples = fs / 50000. Ví dụ 500k/50k = 10 mẫu.
        min_samples = fs / 50000.0
        
        valid_diffs = diffs[diffs > min_samples] 
        # Nếu sau khi lọc mà hết dữ liệu (tức là chỉ toàn xung tần số cao),
        # thì có thể đây là lúc động cơ đứng yên nhưng PWM vẫn chạy -> Freq = 0
        
        if valid_diffs.size > 0:
            # FIX: Use MEAN for higher resolution (Quantization noise cancels out)
            # Median is good for outliers, but Mean better for precision if signal clean
            avg_period = np.mean(valid_diffs)
            if avg_period > 0: freq = fs / avg_period
    duty = float(np.mean(hi)) * 100.0
    return vpp, freq, duty

def stats_sine(x, fs): return stats_pwm(x, fs)
def rms(x): return 0.0 if x.size == 0 else float(np.sqrt(np.mean(x*x)))

def calc_phase_shift(y1, y2, freq, fs):
    # Tính pha trên sóng bao (mượt)
    if len(y1) < 500: return 0.0
    # FIX: Reduce window 200->20 for High Frequency (>500Hz) support
    s1 = smooth(y1, 20)
    s2 = smooth(y2, 20)
    # FIX: Use global function
    c1 = find_robust_edges(s1, 20)
    c2 = find_robust_edges(s2, 20)

    if len(c1) > 0 and len(c2) > 0:
        # FIX: Multi-Cycle Averaging
        # Calculate shift for EVERY valid edge pair
        
        # Calculate Average Period first from all edges (High precision)
        period = 0.0
        if len(c1) > 1: period = np.mean(np.diff(c1))
        elif len(c2) > 1: period = np.mean(np.diff(c2))
        elif freq > 0: period = fs / freq
        else: return 0.0
        
        if period == 0: return 0.0
        
        # Collect all valid phase shifts
        shifts = []
        for i1 in c1:
            # Find nearest neighbor in c2
            dist = c2 - i1
            # Filter to find the closest one within +/- 0.6 period (to handle +/- 180 deg)
            valid_dists = dist[np.abs(dist) < 0.6 * period]
            if len(valid_dists) > 0:
                # Take the one with smallest absolute distance
                d = valid_dists[np.argmin(np.abs(valid_dists))]
                shifts.append(d)
        
        if len(shifts) == 0: return 0.0
        
        # Use MEDIAN to ignore glitches
        avg_delta = np.median(shifts)
        
        angle = (avg_delta / period) * 360.0
        
        # Normalize to -180..180
        while angle > 180: angle -= 360
        while angle < -180: angle += 360
        return angle
    return 0.0

def stabilize_waveform(y, threshold_ratio=0.5):
    """
    Tìm cạnh lên đầu tiên và trả về độ dịch chuyển cần thiết
    để neo cạnh đó vào vị trí cố định (index 10)
    """
    n = len(y)
    if n < 50: return 0
    
    vmin, vmax = np.min(y), np.max(y)
    if (vmax - vmin) < 0.2: return 0 
    
    mid = vmin + (vmax - vmin) * threshold_ratio
    
    # Tìm điểm cắt lên trong 20 mẫu đầu (Chỉ sửa sai số Trigger nhỏ)
    # Nếu tìm quá xa (>20) nghĩa là Trigger phần cứng bắt vào xung khác, không nên dịch quá nhiều.
    search_limit = min(n-1, 20)
    for i in range(search_limit):
        if y[i] < mid and y[i+1] >= mid:
            # Tìm thấy cạnh tại i. 
            # Muốn neo nó vào vị trí 10.
            # Shift = Target - Current = 10 - i
            return 10 - i
            
    return 0

def low_pass_filter(y, window_size=50):
    """
    Bộ lọc Moving Average đơn giản để chuyển PWM -> Sine
    window_size: 50 mẫu (với SR=500k, 50 mẫu ~ 10kHz cutoff)
    """
    if len(y) < window_size: return y
    window = np.ones(int(window_size)) / float(window_size)
    return np.convolve(y, window, 'same')

def fast_smooth(y, window_size=50):
    """
    Bộ lọc Moving Average siêu tốc độ dùng CumSum (O(n))
    Thay thế cho convolve (O(n*k)) bị chậm khi buffer lớn (24k mẫu).
    """
    if len(y) < window_size: return y
    w = int(window_size)
    cumsum = np.cumsum(np.insert(y, 0, 0))
    # Moving Average: (cumsum[i] - cumsum[i-w]) / w
    # Tuy nhiên để giữ phase (mode='same'), ta cần shift dữ liệu
    # Cách đơn giản nhất cho visualization là tính valid range rồi pad
    
    ma = (cumsum[w:] - cumsum[:-w]) / float(w)
    
    # Pad đầu đuôi để giữ nguyên length (tương đương mode='same')
    pad_len = (w - 1) // 2
    
    # Pad constant (giữ giá trị biên) tốt hơn là zero padding
    # để tránh artifact bị tụt về 0 ở 2 đầu
    res = np.empty_like(y)
    res[pad_len : pad_len + len(ma)] = ma
    res[:pad_len] = ma[0] # Pad trái bằng giá trị đầu tiên của MA
    res[pad_len + len(ma):] = ma[-1] # Pad phải bằng giá trị cuối
    
    return res

def stats_sine(y, sr):
    """
    Tính thông số cho sóng Sin (sau khi Filter hiển thị)
    """
    # Tuy nhiên, filter hiển thị (Window 50) chưa đủ để lọc sạch PWM ripple cho việc đếm tần số.
    # -> Cần lọc thêm một lớp nữa thật mạnh (Heavy LPF) để đếm xung.
    
    # --- V4.50 FIX: DUAL FILTERING STRATEGY ---
    
    # Path A: Light Filter for VOLTAGE/DUTY (Preserve Amplitude)
    # RAW MODE: Window 1 = No Filter
    y_volt = low_pass_filter(y, window_size=1)
    
    # Path B: Medium Filter for FREQUENCY (Robust Zero Crossing)
    # RESTORED: Need filter to extract Motor Hz from raw PWM (15kHz)
    y_freq = low_pass_filter(y, window_size=20)
    
    # 1. Calculate Voltages (Use y_volt)
    # Remove DC Offset first for RMS calculation
    y_ac_volt = y_volt - np.mean(y_volt)
    
    v_max = np.max(y_volt)
    v_min = np.min(y_volt)
    v_pp = v_max - v_min
    
    v_rms = np.std(y_volt)
    
    # Duty Cycle (Approximated from Vrms of Light Signal)
    # Sine Wave 3.3Vpp -> Vrms = 1.16V.
    duty = (v_rms / 1.16) * 100
    if duty > 100: duty = 100
    
    # 2. Calculate Frequency (Use y_freq)
    freq = 0.0
    
    # Dùng find_robust_edges trên tín hiệu đã lọc mạnh (y_freq)
    edges = find_robust_edges(y_freq)
    
    if len(edges) >= 2:
        diffs = np.diff(edges)
        if len(diffs) > 0:
            avg_period = np.mean(diffs)
            if avg_period > 0:
                freq = sr / avg_period
    
    # Fallback to FFT only if Time Domain failed (e.g. extremely noisy)
    if freq == 0.0:
         try:
            n = len(y_ac_volt)
            if n > 0:
                fft_vals = np.abs(np.fft.rfft(y_ac_volt))
                fft_freqs = np.fft.rfftfreq(n, d=1.0/sr)
                fft_vals[0] = 0
                valid_idxs = np.where((fft_freqs >= 1) & (fft_freqs <= 2000))[0]
                if len(valid_idxs) > 0:
                    peak_idx = valid_idxs[np.argmax(fft_vals[valid_idxs])]
                    freq = fft_freqs[peak_idx]
         except: pass
            
    # 3. Ước lượng Duty Cycle tương đương (dựa trên biên độ AC)
    v_peak = v_rms * 1.414
    duty_equiv = (v_peak / 1.65) * 100.0
    if duty_equiv > 100: duty_equiv = 100.0
    
    return v_rms, freq, duty_equiv
