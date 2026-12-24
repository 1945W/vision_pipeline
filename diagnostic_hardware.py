import sys
import time
import cv2

def test_capture_cards():
    print("=== CAPTURE CARD DIAGNOSTICS (NVision 2.0) ===")
    backends = [
        ("CAP_DSHOW", cv2.CAP_DSHOW),
        ("CAP_MSMF", cv2.CAP_MSMF)
    ]
    codecs = [
        ("MJPG", cv2.VideoWriter_fourcc(*'MJPG')),
        ("NV12", cv2.VideoWriter_fourcc(*'NV12'))
    ]
    resolutions = [
        (1920, 1080),
        (1280, 720)
    ]
    Object_fps = 120

    results = []

    # Let's check indices 0 to 4
    for index in range(5):
        for b_name, b_val in backends:
            cap = cv2.VideoCapture(index, b_val)
            if not cap.isOpened():
                cap.release()
                continue
            
            # Check if this might be NVision 2.0 or print index
            # Read backend name or backend specific properties if available
            print(f"\nTesting camera index {index} with backend {b_name}...")
            
            for c_name, c_val in codecs:
                for width, height in resolutions:
                    cap.set(cv2.CAP_PROP_FOURCC, c_val)
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                    cap.set(cv2.CAP_PROP_FPS, Object_fps)

                    actual_w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
                    actual_h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
                    actual_fps_req = cap.get(cv2.CAP_PROP_FPS)
                    actual_fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
                    
                    # decode fourcc
                    fourcc_str = "".join([chr((actual_fourcc_int >> 8 * i) & 0xFF) for i in range(4)])

                    # Measure actual FPS over 2 seconds
                    frame_count = 0
                    start_time = time.time()
                    duration = 2.0

                    ret, frame = cap.read()
                    if not ret:
                        results.append({
                            "index": index,
                            "backend": b_name,
                            "codec": c_name,
                            "res": f"{width}x{height}",
                            "status": "Failed to read frame"
                        })
                        continue

                    frame_count += 1
                    while (time.time() - start_time) < duration:
                        ret, frame = cap.read()
                        if ret:
                            frame_count += 1
                        else:
                            break

                    elapsed = time.time() - start_time
                    measured_fps = frame_count / elapsed if elapsed > 0 else 0

                    res_dict = {
                        "index": index,
                        "backend": b_name,
                        "codec": c_name,
                        "requested_res": f"{width}x{height}",
                        "actual_res": f"{int(actual_w)}x{int(actual_h)}",
                        "fourcc": fourcc_str,
                        "measured_fps": round(measured_fps, 2)
                    }
                    results.append(res_dict)
                    print(f"  [Index {index} | {b_name} | {c_name} | {width}x{height}] Fourcc: {fourcc_str}, Real Res: {int(actual_w)}x{int(actual_h)}, Measured FPS: {measured_fps:.2f}")

            cap.release()

    print("\n--- CAPTURE RESULTS TABLE ---")
    print(f"{'Index':<6} | {'Backend':<10} | {'Codec':<6} | {'Req Res':<11} | {'Act Res':<11} | {'FourCC':<8} | {'Meas FPS':<10}")
    print("-" * 75)
    for r in results:
        if "status" in r:
            print(f"{r['index']:<6} | {r['backend']:<10} | {r['codec']:<6} | {r['res']:<11} | {'N/A':<11} | {'N/A':<8} | {r['status']}")
        else:
            print(f"{r['index']:<6} | {r['backend']:<10} | {r['codec']:<6} | {r['requested_res']:<11} | {r['actual_res']:<11} | {r['fourcc']:<8} | {r['measured_fps']:<10}")

def test_makcu_serial():
    print("\n=== MAKCU SERIAL PORT DIAGNOSTICS (COM3) ===")
    try:
        import serial
    except ImportError:
        print("pyserial is not installed. Attempting pip install pyserial...")
        import subprocess
        subprocess.check_call([sys.executable, "-m", "pip", "install", "pyserial"])
        import serial

    baud_rates = [4000000, 115200]
    
    for baud in baud_rates:
        print(f"\nTrying COM3 at baud rate {baud}...")
        try:
            ser = serial.Serial('COM3', baudrate=baud, timeout=1.0)
            time.sleep(0.5) # allow reset
            
            # Clear input buffer
            ser.reset_input_buffer()
            
            # Send version command
            cmd_ver = b"km.version()\r\n"
            print(f"Sending: {cmd_ver}")
            ser.write(cmd_ver)
            time.sleep(0.3)
            
            resp_ver = ser.read_all()
            print(f"Raw response to version (hex): {resp_ver.hex()}")
            print(f"Raw response to version (text): {resp_ver}")

            # Send move command
            cmd_move = b"km.move(50,0)\r\n"
            print(f"Sending: {cmd_move}")
            ser.write(cmd_move)
            time.sleep(0.3)
            
            resp_move = ser.read_all()
            print(f"Raw response to move (hex): {resp_move.hex()}")
            print(f"Raw response to move (text): {resp_move}")

            ser.close()
        except Exception as e:
            print(f"Error opening/communicating on COM3 at {baud} baud: {e}")

if __name__ == "__main__":
    test_capture_cards()
    test_makcu_serial()
