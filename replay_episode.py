import zipfile
import json
import numpy as np
import cv2
import io
import argparse
import tempfile
import os

def replay(zip_path):
    print(f"Opening {zip_path}...")
    with zipfile.ZipFile(zip_path, 'r') as z:
        # Load metadata
        meta_files = [f for f in z.namelist() if f.endswith('metadata.json')]
        if not meta_files:
            print("No metadata.json found!")
            return
        meta = json.loads(z.read(meta_files[0]).decode('utf-8'))
        print("Metadata:", json.dumps(meta, indent=2))
        
        # Load actions and states
        actions_file = [f for f in z.namelist() if f.endswith('actions.npy')][0]
        states_file = [f for f in z.namelist() if f.endswith('states.npy')][0]
        
        actions = np.load(io.BytesIO(z.read(actions_file)))
        states = np.load(io.BytesIO(z.read(states_file)))
        
        # Extract MP4s to temp files to read with cv2.VideoCapture
        mp4_files = [f for f in z.namelist() if f.endswith('.mp4')]
        caps = {}
        temp_files = []
        for mp4 in mp4_files:
            fd, temp_path = tempfile.mkstemp(suffix=".mp4")
            # Close the file descriptor immediately to avoid resource leaks
            os.close(fd) 
            with open(temp_path, "wb") as f:
                f.write(z.read(mp4))
            caps[mp4.split('/')[-1]] = cv2.VideoCapture(temp_path)
            temp_files.append(temp_path)
            
        print("\n▶️ Starting replay. Press 'q' to stop.")
        
        # Read the first frame limits
        fps = meta.get('fps', 30)
        delay = int(1000 / fps)
        
        for i in range(meta['num_frames']):
            frames = []
            for name, cap in caps.items():
                ret, frame = cap.read()
                if ret:
                    # Put text of camera name
                    cv2.putText(frame, name, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
                    frames.append(frame)
                else:
                    # If frame read fails, append a black image to maintain layout
                    frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
            
            if frames:
                # Resize all to a fixed height to concatenate horizontally
                target_h = 480
                resized_frames = []
                for f in frames:
                    if f is not None and f.size > 0:
                        h, w = f.shape[:2]
                        aspect = w / h
                        new_w = int(target_h * aspect)
                        resized_frames.append(cv2.resize(f, (new_w, target_h)))
                
                concat_frame = cv2.hconcat(resized_frames)
                
                # Add text about actions/states
                text = f"Frame: {i}/{meta['num_frames']}  FPS: {fps}"
                cv2.putText(concat_frame, text, (10, target_h - 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                
                act_L = np.array2string(actions[i][:7], precision=2, suppress_small=True)
                act_R = np.array2string(actions[i][7:14], precision=2, suppress_small=True)
                
                st_L = np.array2string(states[i][:7], precision=2, suppress_small=True)
                st_R = np.array2string(states[i][7:14], precision=2, suppress_small=True)
                
                cv2.putText(concat_frame, f"Act L: {act_L}", (10, target_h - 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                cv2.putText(concat_frame, f"Act R: {act_R}", (10, target_h - 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                
                cv2.putText(concat_frame, f"State L: {st_L}", (10, target_h - 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                cv2.putText(concat_frame, f"State R: {st_R}", (10, target_h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                
                cv2.imshow("Dataset Replay", concat_frame)
                
            if cv2.waitKey(delay) & 0xFF == ord('q'):
                break
                
        for cap in caps.values():
            cap.release()
        cv2.destroyAllWindows()
        
        # Cleanup temp files
        for tf in temp_files:
            try:
                os.remove(tf)
            except:
                pass

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="Path to episode zip file")
    args = parser.parse_args()
    replay(args.file)
