"""차선 마스크 백엔드 (ROS 의존성 없음).

모든 백엔드는 BGR 이미지(ROI)를 받아 같은 크기의 uint8 마스크(차선 255, 나머지 0)를 돌려준다.
- HsvMask: 노란 테이프 색 분할 (기본, 구현명세서 6.1)
- YoloMask: YOLO-seg (구현명세서 6.2). 젯슨은 TensorRT 엔진, 노트북 시험은 onnx
"""
import cv2
import numpy as np


class MaskBackend:
    def __call__(self, bgr):
        raise NotImplementedError


class HsvMask(MaskBackend):
    """설정한 OpenCV HSV 범위(H 0~179)에 해당하는 픽셀을 남긴다."""

    def __init__(self, h_min=18, h_max=35, s_min=80, s_max=255, v_min=80, v_max=255,
                 open_kernel=3, close_kernel=5):
        self.lo = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.hi = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.k_open = np.ones((open_kernel, open_kernel), np.uint8) if open_kernel > 1 else None
        self.k_close = np.ones((close_kernel, close_kernel), np.uint8) if close_kernel > 1 else None

    def __call__(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, self.lo, self.hi)
        if self.k_open is not None:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.k_open)
        if self.k_close is not None:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self.k_close)
        return m


def letterbox(bgr, size):
    """비율 유지 축소 + 회색(114) 여백으로 size x size 정사각형. (이미지, 배율, 위 여백, 왼쪽 여백)."""
    h, w = bgr.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    top, left = (size - nh) // 2, (size - nw) // 2
    out = np.full((size, size, 3), 114, np.uint8)
    out[top:top + nh, left:left + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, top, left


def yolo_seg_mask(pred, proto, shape, size, r, top, left, conf=0.25, iou=0.5):
    """YOLO-seg 출력 -> 원본(ROI) 크기 uint8 마스크. 검출된 차선 마스크를 전부 합친다.
    pred: (4+1+32, N) = cx, cy, w, h, 점수, 마스크 계수 32개 / proto: (32, ph, pw)."""
    h, w = shape[:2]
    scores = pred[4]
    keep = scores > conf
    out = np.zeros((h, w), np.uint8)
    if not keep.any():
        return out
    p = pred[:, keep]
    cx, cy, bw, bh = p[0], p[1], p[2], p[3]
    boxes = np.stack([cx - bw / 2, cy - bh / 2, bw, bh], 1)
    idx = cv2.dnn.NMSBoxes(boxes.tolist(), p[4].tolist(), conf, iou)
    idx = np.array(idx).reshape(-1)
    if len(idx) == 0:
        return out
    c, ph, pw = proto.shape
    m = 1.0 / (1.0 + np.exp(-(p[5:5 + c, idx].T @ proto.reshape(c, -1))))   # (K, ph*pw)
    m = m.reshape(-1, ph, pw)
    sx, sy = pw / size, ph / size
    prob = np.zeros((ph, pw), np.float32)
    for k, i in enumerate(idx):               # 박스 밖은 버림 (ultralytics와 같은 방식)
        x0, y0, bw_, bh_ = boxes[i]
        xa, xb = int(max(x0 * sx, 0)), int(min((x0 + bw_) * sx + 1, pw))
        ya, yb = int(max(y0 * sy, 0)), int(min((y0 + bh_) * sy + 1, ph))
        prob[ya:yb, xa:xb] = np.maximum(prob[ya:yb, xa:xb], m[k, ya:yb, xa:xb])
    # 확률을 먼저 키운 뒤 0.5로 자른다 (작게 자르고 키우면 가는 테이프가 계단처럼 뭉개짐)
    full = cv2.resize(prob, (size, size), interpolation=cv2.INTER_LINEAR)
    nh, nw = int(round(h * r)), int(round(w * r))
    full = full[top:top + nh, left:left + nw]                               # 여백 제거
    out = cv2.resize(full, (w, h), interpolation=cv2.INTER_LINEAR)
    return (out > 0.5).astype(np.uint8) * 255


class _OnnxRunner:
    """노트북 시험용 (onnxruntime)."""

    def __init__(self, path):
        import onnxruntime as ort
        self.s = ort.InferenceSession(path, providers=ort.get_available_providers())
        self.name = self.s.get_inputs()[0].name

    def __call__(self, x):
        pred, proto = self.s.run(None, {self.name: x})
        return pred[0], proto[0]


class _TrtRunner:
    """젯슨용 TensorRT 엔진 실행. pycuda 없이 libcudart를 ctypes로 직접 부른다."""

    def __init__(self, path):
        import ctypes
        import tensorrt as trt
        self.cu = ctypes.CDLL('libcudart.so')
        self.ct = ctypes
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, 'rb') as f:
            self.engine = trt.Runtime(logger).deserialize_cuda_engine(f.read())
        self.ctx = self.engine.create_execution_context()
        self.host, self.dev, self.inputs, self.outputs = {}, {}, [], []
        for i in range(self.engine.num_io_tensors):
            n = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(n))
            dtype = trt.nptype(self.engine.get_tensor_dtype(n))
            self.host[n] = np.empty(shape, dtype)
            ptr = ctypes.c_void_p()
            self._ok(self.cu.cudaMalloc(ctypes.byref(ptr), ctypes.c_size_t(self.host[n].nbytes)))
            self.dev[n] = ptr
            self.ctx.set_tensor_address(n, ptr.value)
            (self.inputs if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT else self.outputs).append(n)
        # 출력 순서: 3차원(예측) 먼저, 4차원(proto) 다음
        self.outputs.sort(key=lambda n: self.host[n].ndim)

    def _ok(self, err):
        if err != 0:
            raise RuntimeError(f'CUDA 오류 {err}')

    def _copy(self, dst, src, n, kind):
        self._ok(self.cu.cudaMemcpy(dst, src, self.ct.c_size_t(n), kind))

    def __call__(self, x):
        n_in = self.inputs[0]
        h = self.host[n_in]
        h[...] = x.astype(h.dtype)
        self._copy(self.dev[n_in], h.ctypes.data_as(self.ct.c_void_p), h.nbytes, 1)   # host -> device
        if not self.ctx.execute_async_v3(0):
            raise RuntimeError('TensorRT 실행 실패')
        self._ok(self.cu.cudaStreamSynchronize(None))
        outs = []
        for n in self.outputs:
            o = self.host[n]
            self._copy(o.ctypes.data_as(self.ct.c_void_p), self.dev[n], o.nbytes, 2)  # device -> host
            outs.append(o.astype(np.float32))
        return outs[0][0], outs[1][0]


class YoloMask(MaskBackend):
    """YOLO-seg (구현명세서 6.2). model: TensorRT .engine(젯슨) 또는 .onnx(노트북 시험).
    입력 BGR ROI -> 같은 크기 uint8 마스크(차선 255). 모델·엔진 파일은 git에 올리지 않는다."""

    def __init__(self, model, conf=0.25, iou=0.5, imgsz=480):
        import os
        model = os.path.expanduser(str(model))
        if not os.path.exists(model):
            raise FileNotFoundError(f'YOLO 모델 파일이 없음: {model}')
        self.run = _TrtRunner(model) if model.endswith('.engine') else _OnnxRunner(model)
        self.conf, self.iou, self.size = float(conf), float(iou), int(imgsz)

    def __call__(self, bgr):
        img, r, top, left = letterbox(bgr, self.size)
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0   # BGR->RGB, NCHW, 0~1
        pred, proto = self.run(np.ascontiguousarray(x))
        return yolo_seg_mask(pred, proto, bgr.shape, self.size, r, top, left, self.conf, self.iou)


def make_backend(name, yolo=None, **hsv_params):
    name = str(name).lower()
    if name == 'hsv':
        return HsvMask(**hsv_params)
    if name == 'yolo':
        return YoloMask(**(yolo or {}))
    raise ValueError(f'모르는 mask_backend: {name} (hsv / yolo)')
