#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
detect3d_node.py
================
3D object detector for EKF-LIOMOT.

Subscribes to a LiDAR point cloud topic (default /points_raw), runs an
OpenMMLab mmdetection3d detector (PointPillars / CenterPoint), and publishes
3D bounding boxes in the exact format EKF-LIOMOT expects on /detect3d:

    std_msgs/Float64MultiArray.data =
        [timestamp,
         type, x, y, z, l, w, h, yaw, score,   # object 0
         type, x, y, z, l, w, h, yaw, score,   # object 1
         ...]

    - timestamp : ROS time (sec) of the LiDAR frame. EKF-LIOMOT matches it to
                  its current laser frame with |t - t_lidar| < 0.05 s.
    - type      : 0 = Car, 1 = Pedestrian, 2 = Cyclist (EKF-LIOMOT tracks
                  type==0 / cars by default).
    - x, y, z   : box center in the LiDAR frame (same frame as /points_raw).
    - l, w, h   : box length / width / height (l along yaw==0 direction).
    - yaw       : heading angle around the z axis (LiDAR frame), radians.
    - score     : detection confidence.

Author: EKF-LIOMOT contributors (detection interface derived from LIMOT).
"""

import os
import sys
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Float64MultiArray

# PointField datatype -> numpy dtype（用于零拷贝解析 PointCloud2）
PC2_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2',
              5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}

# mmdetection3d
import mmdet3d
from mmdet3d.apis import init_model, inference_detector


def _mmdet3d_repo_root():
    """Locate the mmdetection3d source tree (for configs with relative _base_)."""
    env = os.environ.get('MMDET3D_ROOT', '')
    if env and os.path.isdir(os.path.join(env, 'configs')):
        return env
    try:
        return os.path.dirname(os.path.dirname(os.path.abspath(mmdet3d.__file__)))
    except Exception:
        return ''

# ----------------------------------------------------------------------------
# Class-name mapping
# ----------------------------------------------------------------------------
# mmdetection3d KITTI PointPillars-3class config uses:
#   class_names = ['Pedestrian', 'Cyclist', 'Car']
# -> label id:   Pedestrian=0, Cyclist=1, Car=2
# EKF-LIOMOT expects: 0=Car, 1=Pedestrian, 2=Cyclist (and only tracks type==0).
MMDET_TO_DETECTION_TYPE = {
    'Pedestrian': 1,
    'Cyclist': 2,
    'Car': 0,
    # nuScenes CenterPoint classes (fallback mapping)
    'car': 0,
    'truck': 0,
    'bus': 0,
    'pedestrian': 1,
    'bicycle': 2,
    'motorcycle': 2,
    'construction_vehicle': 0,
    'trailer': 0,
}

# Plausible box sizes keyed by EKF-LIOMOT type: (l_min, l_max, w_min, w_max, h_min, h_max).
# KITTI: 3 classes, tight ranges.
DIM_RANGES_KITTI = {
    0: (2.0, 6.0, 1.0, 3.0, 1.0, 2.5),   # Car
    1: (0.3, 1.5, 0.3, 1.5, 1.0, 2.3),   # Pedestrian
    2: (0.8, 3.0, 0.3, 1.5, 1.0, 2.3),   # Cyclist
}
# nuScenes CenterPoint: trucks/buses/trailers all map to type 0 and can be
# much larger; bicycles/pedestrians also differ, so use looser bounds.
DIM_RANGES_NUSCENES = {
    0: (2.0, 18.0, 1.0, 4.0, 1.0, 5.0),   # car/truck/bus/construction/trailer
    1: (0.3, 2.0, 0.3, 1.5, 0.8, 2.5),    # pedestrian
    2: (0.5, 3.0, 0.3, 1.5, 0.8, 2.5),    # bicycle/motorcycle
}


class Detector3DNode(object):
    def __init__(self):
        # -------------------- ROS params --------------------
        # Multiple possible point-cloud topic names across bags. The node
        # subscribes to all of them and infers on whichever actually publishes.
        # Default covers both the KITTI bag (/points_raw) and the Velodyne bag
        # (/velodyne_points). Can be overridden, e.g.:
        #   roslaunch ekf_liomot detect3d.launch cloud_topic:=/velodyne_points
        self.cloud_topic = rospy.get_param('~cloud_topic', '/points_raw')
        extra_topics = rospy.get_param('~extra_cloud_topics', ['/velodyne_points'])
        # roslaunch 的 <param value="[/a,/b]"/> 会把它存成字符串而不是 list，
        # 直接迭代会得到一个个字符（曾经订阅出 '/' 这种非法话题）。这里兜底解析。
        if isinstance(extra_topics, str):
            extra_topics = [t.strip() for t in
                            extra_topics.strip().strip('[]').split(',')
                            if t.strip()]
        elif isinstance(extra_topics, tuple):
            extra_topics = list(extra_topics)
        # Build a de-duplicated list, always including the primary topic.
        self.cloud_topics = [self.cloud_topic] + [t for t in extra_topics
                                                  if t != self.cloud_topic]
        self.detect_topic = rospy.get_param('~detect_topic', '/detect3d')
        self.score_thresh = rospy.get_param('~score_thresh', 0.3)
        self.device = rospy.get_param('~device', 'cuda:0')
        self.model_dir = rospy.get_param('~model_dir', self._default_model_dir())
        # Weights (.pth) live outside the repo by default so the package stays
        # small enough to push to GitHub; can be overridden by ~weights_dir.
        self.weights_dir = (rospy.get_param('~weights_dir', '')
                            or self._default_weights_dir())
        # 'kitti_pointpillars' | 'pointpillars_nus' | 'centerpoint_nus'
        self.model_type = rospy.get_param('~model_type', 'kitti_pointpillars')
        # If true, only publish cars (EKF-LIOMOT only tracks type==0 anyway).
        self.cars_only = rospy.get_param('~cars_only', True)
        # Optionally limit number of published boxes.
        self.max_boxes = rospy.get_param('~max_boxes', 30)

        # -------------------- load model --------------------
        cfg_name, ckpt_name = self._model_files(self.model_type)
        # 允许绝对路径（pointpillars_nus 的配置必须放在 mmdet3d 仓库原位置）
        cfg_path = cfg_name if os.path.isabs(cfg_name) \
            else os.path.join(self.model_dir, cfg_name)
        if os.path.isabs(ckpt_name):
            ckpt_path = ckpt_name
        else:
            # Prefer the external weights dir; fall back to models/ for users
            # who downloaded the checkpoint straight into the package.
            ckpt_path = os.path.join(self.weights_dir, ckpt_name)
            if not os.path.isfile(ckpt_path):
                fallback = os.path.join(self.model_dir, ckpt_name)
                if os.path.isfile(fallback):
                    ckpt_path = fallback
        if not os.path.isfile(cfg_path) or not os.path.isfile(ckpt_path):
            rospy.logfatal(
                'Model files not found: %s / %s\n'
                'Download %s into %s (see README section 3.2)' %
                (cfg_path, ckpt_path, ckpt_name, self.weights_dir))
            sys.exit(1)

        # Honour CPU-only fallback if CUDA is unavailable.
        try:
            import torch
            # 固定输入尺寸下让 cudnn 自动选最快的卷积算法
            torch.backends.cudnn.benchmark = True
            if self.device.startswith('cuda') and not torch.cuda.is_available():
                rospy.logwarn('CUDA not available, falling back to CPU '
                              '(inference will be slow).')
                self.device = 'cpu'
        except Exception:
            self.device = 'cpu'

        rospy.loginfo('Loading detector: %s on %s' % (cfg_name, self.device))
        t0 = time.time()
        self.model = init_model(cfg_path, ckpt_path, device=self.device)
        rospy.loginfo('Detector loaded in %.2f s' % (time.time() - t0))

        # class names from config
        self.class_names = list(
            getattr(self.model.cfg, 'class_names',
                    ['Pedestrian', 'Cyclist', 'Car']))
        rospy.loginfo('Class names: %s' % self.class_names)

        # Plausible box dimensions (l,w,h in meters) per EKF-LIOMOT type.
        # KITTI PointPillars uses tight ranges; nuScenes CenterPoint covers
        # larger trucks/buses (all mapped to type 0) and needs looser limits.
        self.dim_ranges = (DIM_RANGES_NUSCENES
                           if self.model_type.endswith('_nus')
                           else DIM_RANGES_KITTI)

        # Point features the model expects. KITTI PointPillars uses
        # (x,y,z,intensity)=4; nuScenes CenterPoint uses (x,y,z,intensity,ring)=5.
        self.point_dim = 5 if self.model_type.endswith('_nus') else 4
        rospy.loginfo('Point feature dim: %d' % self.point_dim)

        # 模型的有效检测范围（推理前先裁剪点云，能明显降低体素化开销，
        # 尤其是 CPU 或大模型时；范围外的点在 pillar 化时本来也会被裁掉）
        pcr = getattr(self.model.cfg, 'point_cloud_range', None)
        try:
            pcr = [float(v) for v in pcr]
            self.point_range = pcr if len(pcr) == 6 else None
        except Exception:
            self.point_range = None
        if self.point_range is not None:
            rospy.loginfo('Detection range: %s' % self.point_range)
        # 把 64 线 radar 的 ring 归一到 nuScenes 训练时的 0~31
        self.normalize_ring = rospy.get_param('~normalize_ring', True)

        # -------------------- 推理预热 --------------------
        # 第一次 forward 要建 cudnn 算法/分配显存，会慢一个数量级。
        # 启动时先空跑一次，避免第一帧吃掉 0.6s 把延迟基准拖坏。
        self._warmup()

        # -------------------- ROS I/O --------------------
        self.pub = rospy.Publisher(self.detect_topic, Float64MultiArray,
                                   queue_size=1)
        # Lock onto the first topic that actually delivers data. If two bags
        # were ever played together, we must not mix timestamps from both.
        self.active_topic = None
        self.frame_count = 0
        self.skipped = 0

        # 只保留"最新一帧"点云：回调里不做任何计算，只把 msg 存进槽位；
        # 独立线程取出槽位里的最新帧推理。这样无论推理多慢，处理的永远是
        # 当前最新点云，队列不会堆积，检测框的滞后时间恒定 = 单帧推理耗时。
        # （之前用 busy 标志在回调里直接推理：一旦推理慢于 10Hz，被丢掉的帧
        #  和新帧的先后关系不可控，实测 age 会从 200ms 一路涨到 400ms+，
        #  超过 detect_max_age 后被建图端全部丢弃 -> 表现为"跑一会就不识别了"。）
        self._slot_lock = threading.Lock()
        self._slot_msg = None
        self._slot_t = 0.0
        self._stop = False
        self._worker = threading.Thread(target=self._worker_loop,
                                        name='infer_worker', daemon=True)
        self._worker.start()

        # Keep a handle to every subscriber so they aren't garbage-collected.
        self.subs = [
            rospy.Subscriber(t, PointCloud2, self._make_callback(t),
                             queue_size=1, buff_size=2 ** 24)
            for t in self.cloud_topics
        ]
        rospy.loginfo('Subscribed %s -> publishing %s' %
                      (self.cloud_topics, self.detect_topic))

    @staticmethod
    def _default_model_dir():
        """Resolve <ekf_liomot>/models both from catkin install and source tree."""
        try:
            import rospkg
            return os.path.join(rospkg.RosPack().get_path('ekf_liomot'), 'models')
        except Exception:
            here = os.path.dirname(os.path.abspath(__file__))
            return os.path.normpath(os.path.join(here, '..', 'models'))

    @staticmethod
    def _default_weights_dir():
        """Local cache for .pth weights, kept outside the git repo."""
        env = os.environ.get('EKFLIOMOT_WEIGHTS_DIR', '')
        if env:
            return env
        return os.path.expanduser('~/.cache/ekf_liomot/models')

    def _warmup(self):
        """空跑一次推理，把 cudnn 算法选择和显存分配提前做掉。"""
        if self.point_range is None:
            return
        try:
            r = self.point_range
            rng = np.random.RandomState(0)
            # 点数要和真实一帧接近（64 线一帧约 12 万点）：
            # cudnn 会按首个输入的形状选算法，用 2 万点预热的话，
            # 真正第一帧换个形状还要重新调优，实测会飙到 400ms+。
            n = rospy.get_param('~warmup_points', 120000)
            dummy = np.empty((n, self.point_dim), dtype=np.float32)
            dummy[:, 0] = rng.uniform(r[0] + 1, r[3] - 1, n)
            dummy[:, 1] = rng.uniform(r[1] + 1, r[4] - 1, n)
            dummy[:, 2] = rng.uniform(0.0, 1.5, n)
            if self.point_dim > 3:
                dummy[:, 3] = rng.uniform(0, 1, n)
            if self.point_dim > 4:
                dummy[:, 4] = rng.uniform(0, 31, n)
            t0 = time.time()
            inference_detector(self.model, dummy)
            rospy.loginfo('Warmup done in %.2f s' % (time.time() - t0))
        except Exception as e:
            rospy.logwarn('Warmup failed (ignore): %s' % str(e))

    def _worker_loop(self):
        """独立线程：不断取"最新一帧"点云做推理。"""
        while not self._stop and not rospy.is_shutdown():
            with self._slot_lock:
                msg = self._slot_msg
                t_recv = self._slot_t
                self._slot_msg = None
            if msg is None:
                time.sleep(0.001)
                continue
            try:
                self._process(msg, t_recv)
            except Exception as e:
                rospy.logerr('Inference failed: %s' % str(e))

    def _make_callback(self, topic):
        """Wrap cloud_callback so only one (the first active) topic is used."""
        def cb(msg):
            if self.active_topic is None:
                self.active_topic = topic
                rospy.loginfo('Using point-cloud topic: %s' % topic)
            elif self.active_topic != topic:
                return
            self.cloud_callback(msg)
        return cb

    def _model_files(self, model_type):
        if model_type == 'kitti_pointpillars':
            return (
                'pointpillars_hv_secfpn_8xb6-160e_kitti-3d-3class.py',
                'hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_'
                '20220301_150306-37dc2420.pth')
        elif model_type == 'centerpoint_nus':
            return (
                'centerpoint_pillar02_second_secfpn_head-circlenms_'
                '8xb4-cyclic-20e_nus-3d.py',
                'centerpoint_02pillar_second_secfpn_circlenms_4x8_'
                'cyclic_20e_nus_20220811_031844-191a3822.pth')
        elif model_type == 'pointpillars_nus':
            # nuScenes PointPillars：同样是 nuScenes 域（360°、±50m、10 类），
            # 但只有 pillar + FPN，比 CenterPoint 的 SECOND 主干轻很多，
            # 在 3060 上能跑到 10Hz 量级。配置直接取 mmdet3d 仓库里的官方文件
            # （它带 _base_ 相对引用，必须在原位置加载）。
            repo = _mmdet3d_repo_root()
            default_cfg = os.path.join(
                repo, 'configs', 'pointpillars',
                'pointpillars_hv_secfpn_sbn-all_8xb4-2x_nus-3d.py'
            ) if repo else ''
            cfg = rospy.get_param('~pp_nus_config', default_cfg)
            return (cfg, 'hv_pointpillars_secfpn_sbn-all_4x8_2x_nus-3d_'
                         '20210826_225857-f19d00a3.pth')
        else:
            raise ValueError('Unknown model_type: %s' % model_type)

    def _cloud_to_numpy(self, msg):
        """Extract point features from PointCloud2 as float32 (N, point_dim).

        KITTI PointPillars wants (x,y,z,intensity); nuScenes models want
        (x,y,z,intensity,ring). Missing channels are zero-filled.

        这里用 numpy 结构化 dtype 直接 zero-copy 解析 msg.data，
        不再走 point_cloud2.read_points() 的 Python 逐点生成器
        （12 万点逐点读取要 100ms 量级，是之前单帧 0.22s 的主要开销之一）。
        """
        names = {'x', 'y', 'z', 'intensity', 'ring', 'time'}
        fnames, fformats, foffsets = [], [], []
        for f in msg.fields:
            if f.name not in names:
                continue
            dt = PC2_DTYPES.get(f.datatype)
            if dt is None:
                continue
            fnames.append(f.name)
            fformats.append(dt)
            foffsets.append(f.offset)
        if not {'x', 'y', 'z'} <= set(fnames):
            return np.zeros((0, self.point_dim), dtype=np.float32)

        np_dtype = np.dtype({'names': fnames, 'formats': fformats,
                             'offsets': foffsets, 'itemsize': msg.point_step})
        if msg.is_bigendian:
            np_dtype = np_dtype.newbyteorder('>')
        n = msg.width * msg.height
        try:
            raw = np.frombuffer(msg.data, dtype=np_dtype, count=n)
        except Exception:
            return np.zeros((0, self.point_dim), dtype=np.float32)
        if raw.size == 0:
            return np.zeros((0, self.point_dim), dtype=np.float32)

        pts = np.zeros((raw.size, self.point_dim), dtype=np.float32)
        pts[:, 0] = raw['x']
        pts[:, 1] = raw['y']
        pts[:, 2] = raw['z']
        if 'intensity' in fnames and self.point_dim > 3:
            pts[:, 3] = raw['intensity']
        if self.point_dim >= 5:
            if 'ring' in fnames:
                pts[:, 4] = raw['ring']
            elif 'time' in fnames:
                pts[:, 4] = raw['time']

        # 去掉 NaN/Inf 和常见的"全零点"（部分驱动补的空点）
        good = np.isfinite(pts).all(axis=1)
        good &= ~((pts[:, 0] == 0) & (pts[:, 1] == 0) & (pts[:, 2] == 0))
        pts = pts[good]

        # nuScenes 训练时 ring 是 0~31（32 线），本车是 0~63（64 线）。
        # 第 5 通道会直接进 PillarFeatureNet，分布错位会明显掉精度，
        # 所以按比例把它归一到训练时的量纲。
        if (self.point_dim >= 5 and self.normalize_ring
                and 'ring' in fnames and pts.shape[0] > 0):
            rmax = float(np.max(pts[:, 4]))
            if rmax > 31.5:
                pts[:, 4] *= (31.0 / rmax)
        return pts

    def _detection_type(self, label_id):
        if 0 <= label_id < len(self.class_names):
            name = self.class_names[label_id]
        else:
            return None
        return MMDET_TO_DETECTION_TYPE.get(name)

    def cloud_callback(self, msg):
        # 回调里只登记"最新一帧"，不做任何计算。
        # 推理在 worker 线程里做，永远处理最新数据，队列不会积压。
        with self._slot_lock:
            if self._slot_msg is not None:
                self.skipped += 1
            self._slot_msg = msg
            self._slot_t = time.time()

    def _process(self, msg, t_recv):
        t_start = time.time()
        try:
            pts = self._cloud_to_numpy(msg)
            if pts.shape[0] < 10:
                rospy.logwarn_throttle(5.0, 'Too few points: %d' % pts.shape[0])
                self._publish_empty(msg.header.stamp.to_sec())
                return

            # 裁到模型有效范围内（范围外点对结果无贡献，只会拖慢推理）
            if self.point_range is not None:
                r = self.point_range
                keep = ((pts[:, 0] > r[0] - 1.0) & (pts[:, 0] < r[3] + 1.0) &
                        (pts[:, 1] > r[1] - 1.0) & (pts[:, 1] < r[4] + 1.0) &
                        (pts[:, 2] > r[2] - 0.5) & (pts[:, 2] < r[5] + 0.5))
                pts = pts[keep]
                if pts.shape[0] < 10:
                    rospy.logwarn_throttle(5.0,
                                           'Too few points in range: %d' % pts.shape[0])
                    self._publish_empty(msg.header.stamp.to_sec())
                    return

            t_inf = time.time()
            # Inference. mmdet3d pipeline handles the [0,-40,-3,70,40,1]
            # range filtering internally.
            result, _ = inference_detector(self.model, pts)
            inst = result.pred_instances_3d
            # LiDARInstance3DBoxes 的列顺序固定：
            #   [x, y, z, l, w, h, yaw]            7 列（KITTI PointPillars）
            #   [x, y, z, l, w, h, yaw, vx, vy]    9 列（nuScenes 模型带速度）
            # 所以不能按 7 个变量直接解包，否则 nuScenes 模型会报
            # "too many values to unpack (expected 7)"。
            boxes = np.asarray(inst.bboxes_3d.tensor.cpu().numpy(), dtype=np.float32)
            if boxes.size and boxes.shape[1] < 7:
                rospy.logerr_throttle(5.0, 'Unexpected box dim: %s' % (boxes.shape,))
                self._publish_empty(msg.header.stamp.to_sec())
                return
            labels = np.asarray(inst.labels_3d.cpu().numpy()).astype(int)
            scores = np.asarray(inst.scores_3d.cpu().numpy())

            data = [msg.header.stamp.to_sec()]
            n_pub = 0
            for i in range(len(boxes)):
                score = float(scores[i])
                if score < self.score_thresh:
                    continue
                det_type = self._detection_type(labels[i])
                if det_type is None:
                    continue
                if self.cars_only and det_type != 0:
                    continue

                row = boxes[i]
                # 按列索引取值，兼容 7 列 / 9 列；多余的 vx,vy 直接忽略
                x, y, z = float(row[0]), float(row[1]), float(row[2])
                l, w, h = float(row[3]), float(row[4]), float(row[5])
                yaw = float(row[6])
                # 偶发退化框（尺寸突然接近 0/异常大）直接丢掉，避免 RViz 一帧闪烁和漏滤动态点
                if not (np.isfinite(l) and np.isfinite(w) and np.isfinite(h) and
                        0.2 < l < 20.0 and 0.2 < w < 10.0 and 0.2 < h < 10.0):
                    rospy.logwarn_throttle(
                        5.0, 'Degenerate box skipped: l=%.2f w=%.2f h=%.2f' % (l, w, h))
                    continue

                # 按类别做尺寸合理性检查，过滤检测器偶发的“短一帧”输出
                # 范围随模型区分（KITTI 严格 / nuScenes 宽松）
                lmin, lmax, wmin, wmax, hmin, hmax = self.dim_ranges[det_type]
                if not (lmin < l < lmax and wmin < w < wmax and hmin < h < hmax):
                    rospy.logwarn_throttle(
                        5.0, 'Implausible %s box skipped: l=%.2f w=%.2f h=%.2f' %
                        ({0: 'Car', 1: 'Ped', 2: 'Cyclist'}[det_type], l, w, h))
                    continue

                # mmdet3d LiDARInstance3DBoxes is already [l,w,h]; EKF-LIOMOT wants [l,w,h].
                data.extend([
                    float(det_type),  # type
                    x, y, z,            # center in LiDAR frame
                    l, w, h,            # l, w, h (no swap)
                    yaw,                # yaw around z
                    score,              # confidence
                ])
                n_pub += 1
                if n_pub >= self.max_boxes:
                    break

            out = Float64MultiArray()
            out.data = data
            self.pub.publish(out)

            self.frame_count += 1
            # 日志直接给出"转化/推理/端到端滞后"三段耗时：
            #   conv  = 点云解析（纯 Python 逐点读曾是 100ms 级）
            #   infer = 网络前向
            #   lag   = 从收到点云到发布检测框的总滞后（建图端 detect_max_age 要能覆盖它）
            if self.frame_count % 10 == 1:
                now = time.time()
                rospy.loginfo(
                    'Frame %d: %d pts -> %d boxes (conv %.0fms infer %.0fms '
                    'lag %.0fms, skipped %d)' %
                    (self.frame_count, pts.shape[0], n_pub,
                     (t_inf - t_start) * 1000.0,
                     (now - t_inf) * 1000.0,
                     (now - t_recv) * 1000.0, self.skipped))
        except Exception as e:
            rospy.logerr('Inference failed: %s' % str(e))

    def _publish_empty(self, stamp):
        """Publish a detection message with only the timestamp (no objects)."""
        out = Float64MultiArray()
        out.data = [stamp]
        self.pub.publish(out)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    rospy.init_node('detect3d_node', anonymous=True)
    node = Detector3DNode()
    node.run()
