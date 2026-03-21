import zipfile
import json
import numpy as np
import io

zip_path = r"c:\Users\User\Downloads\isaac-sim-4.2\curobo\episode_0001.zip"
out_data = {}

try:
    with zipfile.ZipFile(zip_path, 'r') as z:
        out_data['files'] = [{'name': info.filename, 'size': info.file_size} for info in z.infolist()]
        
        meta_files = [f for f in z.namelist() if f.endswith('metadata.json')]
        if meta_files:
            with z.open(meta_files[0]) as f:
                out_data['metadata'] = json.loads(f.read().decode('utf-8'))
                
        out_data['numpy_arrays'] = {}
        npy_files = [f for f in z.namelist() if f.endswith('.npy')]
        for npy in npy_files:
            with z.open(npy) as f:
                arr = np.load(io.BytesIO(f.read()))
                out_data['numpy_arrays'][npy] = {
                    'shape': arr.shape,
                    'dtype': str(arr.dtype),
                    'first_element': arr[0].tolist() if len(arr.shape) > 0 and arr.shape[0] > 0 else None
                }
except Exception as e:
    out_data['error'] = str(e)

with open('check_out.json', 'w') as f:
    json.dump(out_data, f, indent=2)
