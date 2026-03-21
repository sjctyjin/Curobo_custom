import cv2
import numpy as np
import os
import argparse
import time

def main():
    parser = argparse.ArgumentParser(description="Replay recorded dual-arm episode data")
    parser.add_argument("--ep", type=str, required=True, help="Path to episode folder (e.g. recorded_data/episode_0001)")
    parser.add_argument("--fps", type=int, default=30, help="Target playback FPS")
    args = parser.parse_args()

    ep_dir = args.ep
    if not os.path.exists(ep_dir):
        print(f"❌ Episode folder not found: {ep_dir}")
        return

    # 1. Load data arrays
    try:
        actions = np.load(os.path.join(ep_dir, "actions.npy"))
        states = np.load(os.path.join(ep_dir, "states.npy"))
        print(f"✅ Loaded NumPy data. Frames: {len(actions)}")
    except Exception as e:
        print(f"❌ Failed to load NumPy arrays: {e}")
        return

    # 2. Open video streams
    cam_names = ["cam_chest", "cam_left_wrist", "cam_right_wrist"]
    caps = {}
    for name in cam_names:
        vid_path = os.path.join(ep_dir, f"{name}.mp4")
        if os.path.exists(vid_path):
            caps[name] = cv2.VideoCapture(vid_path)
            print(f"✅ Opened video: {name}.mp4")
        else:
            print(f"⚠️ Warning: Missing video {name}.mp4")

    if not caps:
        print("❌ No videos found to play.")
        return

    # Playback loop
    frame_idx = 0
    total_frames = len(actions)
    paused = False

    print("\n🎮 Playback Controls:")
    print("  [SPACE] - Pause / Resume")
    print("  [A] / [D] - Step backward / forward (when paused)")
    print("  [Q] or [ESC] - Quit")

    cv2.namedWindow("Dataset Replay", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Dataset Replay", 1600, 600)

    delay = int(1000 / args.fps)

    while frame_idx < total_frames and frame_idx >= 0:
        # Read frames
        frames = []
        for name in cam_names:
            if name in caps:
                cap = caps[name]
                # Seek to frame if we stepped manually
                cap.set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
                ret, frame = cap.read()
                if ret:
                    # Add camera name label
                    cv2.putText(frame, f"{name}.mp4", (10, 30), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                    frames.append(frame)
                else:
                    frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
            else:
                frames.append(np.zeros((480, 640, 3), dtype=np.uint8))

        # Concatenate horizontally
        display = np.hstack(frames)

        # Get current state and action
        act = actions[frame_idx]
        st = states[frame_idx]

        # Draw info text on the first frame (chest cam usually)
        info_x, info_y = 10, display.shape[0] - 120
        lh = 22

        cv2.putText(display, f"Frame: {frame_idx}/{total_frames-1}  FPS: {args.fps}", 
                    (info_x, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        
        info_y += lh
        cv2.putText(display, f"Act L: [{act[0]:.2f} {act[1]:.2f} {act[2]:.2f} {act[3]:.2f} {act[4]:.2f} {act[5]:.2f} {act[6]:.2f}]", 
                    (info_x, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        
        info_y += lh
        cv2.putText(display, f"Act R: [{act[7]:.2f} {act[8]:.2f} {act[9]:.2f} {act[10]:.2f} {act[11]:.2f} {act[12]:.2f} {act[13]:.2f}]", 
                    (info_x, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

        info_y += lh
        cv2.putText(display, f"State L: [{st[0]:.2f} {st[1]:.2f} {st[2]:.2f} {st[3]:.2f} {st[4]:.2f} {st[5]:.2f} {st[6]:.2f}]", 
                    (info_x, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        
        info_y += lh
        cv2.putText(display, f"State R: [{st[7]:.2f} {st[8]:.2f} {st[9]:.2f} {st[10]:.2f} {st[11]:.2f} {st[12]:.2f} {st[13]:.2f}]", 
                    (info_x, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        if paused:
            cv2.putText(display, "PAUSED", (display.shape[1]//2 - 50, 50), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)

        cv2.imshow("Dataset Replay", display)

        # Handle keypresses
        wait_time = 0 if paused else delay
        key = cv2.waitKey(wait_time) & 0xFF

        if key == ord('q') or key == 27: # Q or ESC
            break
        elif key == ord(' '):  # SPACE
            paused = not paused
        elif key == ord('a') and paused:
            frame_idx = max(0, frame_idx - 1)
        elif key == ord('d') and paused:
            frame_idx = min(total_frames - 1, frame_idx + 1)
        elif not paused:
            frame_idx += 1

    # Cleanup
    for cap in caps.values():
        cap.release()
    cv2.destroyAllWindows()
    print("Replay finished.")

if __name__ == "__main__":
    main()
