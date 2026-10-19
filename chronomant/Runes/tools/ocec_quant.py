# OCEC ONNX -> ESP-DL .espdl (int8, ESP32-S3)
import sys, glob, cv2, numpy as np, torch, onnx
from onnx import shape_inference
from torch.utils.data import DataLoader, Dataset
from esp_ppq.api import espdl_quantize_onnx

name, bits = sys.argv[1], int(sys.argv[2])
src, fixed = f'models/ocec_{name}.onnx', f'out/ocec_{name}_b1.onnx'
m = onnx.load(src)
for t in list(m.graph.input) + list(m.graph.output):
    t.type.tensor_type.shape.dim[0].dim_value = 1
onnx.save(shape_inference.infer_shapes(m), fixed)

def prep(f):
    im = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2RGB)
    im = cv2.medianBlur(im, 3)
    h = im.shape[0]
    im = im[int(h * 0.2):int(h * 0.8)]
    return cv2.resize(im, (40, 24), interpolation=cv2.INTER_AREA).astype(np.float32).transpose(2, 0, 1) / 255

files = sorted(glob.glob('data/*/*.jpg'))
class DS(Dataset):
    def __len__(self): return len(files)
    def __getitem__(self, i): return torch.from_numpy(prep(files[i]))
dl = DataLoader(DS(), batch_size=1, shuffle=True)

g = espdl_quantize_onnx(onnx_import_file=fixed, espdl_export_file=f'out/ocec_{name}_{bits}.espdl',
                        calib_dataloader=dl, calib_steps=len(files), input_shape=[1, 3, 24, 40],
                        target='esp32s3', num_of_bits=bits, collate_fn=lambda x: x.to('cpu'),
                        device='cpu', error_report=False, skip_export=False, export_test_values=False, verbose=0)

from esp_ppq.executor import TorchExecutor
import onnxruntime as ort
ex = TorchExecutor(graph=g, device='cpu')
ref = ort.InferenceSession(fixed)
ok = {'q': [0, 0], 'f': [0, 0]}; diff = []
for p, lab in (('Open', 1), ('Closed', 0)):
    for f in sorted(glob.glob(f'data/{p}/*.jpg')):
        x = prep(f)[None]
        q = float(ex.forward(inputs=torch.from_numpy(x))[0].reshape(-1)[0])
        r = float(ref.run(None, {'images': x})[0].reshape(-1)[0])
        diff.append(abs(q - r))
        ok['q'][lab] += (q > 0.5) == lab; ok['f'][lab] += (r > 0.5) == lab
n = len(files) // 2
print(f'bits {bits}: float open {ok["f"][1]}/{n} closed {ok["f"][0]}/{n} | quant open {ok["q"][1]}/{n} closed {ok["q"][0]}/{n} | mean |dp| {np.mean(diff):.3f} max {np.max(diff):.3f}')
