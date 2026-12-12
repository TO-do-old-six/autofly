#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Autofly 离线逻辑校验器（纯标准库，macOS / Linux 均可运行）
=========================================================

本脚本不依赖 ROS / 硬件，通过对仓库内源码、launch、CMakeLists、package.xml
做**真实解析**，验证整套无人机自主飞行逻辑是否自洽、可跑通：

  [1] python-syntax    全部 .py 能否通过编译（ROS Noetic 是 python3）
  [2] launch-xml       全部 .launch 是否格式合法
  [3] launch-semantics <arg> 用法、$(find)/$(arg) 解析、node 可执行体存在性、引用文件存在性
  [4] package-deps     package.xml / CMakeLists 一致性、跨包依赖声明
  [5] msg-refs         C++ 里 #include 的 msg 头文件 / 使用到的消息类型是否真实存在
  [6] hardcoded-paths  源码/脚本里不允许家目录绝对路径（/home/<用户> 之类）
  [7] assets-config    模型权重、雷达 xfer_format 与 FAST-LIO lidar_type、网段等一致性
  [8] topic-chain       解析所有 advertise/subscribe（含 NodeHandle 私有命名空间、
                       参数化话题、roslaunch include/arg 与 remap）后，校验主链路是否闭环

用法::

    python3 tools/verify_logic.py                  # 校验当前仓库
    python3 tools/verify_logic.py --repo /path     # 校验指定目录
    python3 tools/verify_logic.py --report docs/VERIFICATION.md
    python3 tools/verify_logic.py -v               # 打印 INFO 级明细

退出码: 0 = 无 ERROR（可能含 WARN），1 = 存在 ERROR
"""

import argparse
import io
import json
import os
import re
import sys
import time
import xml.etree.ElementTree as ET
from collections import defaultdict, OrderedDict

ERROR, WARN, INFO = "ERROR", "WARN", "INFO"

# --------------------------------------------------------------------------
# 结果记录与报告
# --------------------------------------------------------------------------


class Report(object):
    def __init__(self):
        self.items = []
        self.checks = OrderedDict()

    def add(self, level, check, message, location=""):
        self.items.append((level, check, message, location))
        entry = self.checks.setdefault(check, {"error": 0, "warn": 0, "info": 0})
        entry[level.lower()] += 1

    def error(self, check, message, location=""):
        self.add(ERROR, check, message, location)

    def warn(self, check, message, location=""):
        self.add(WARN, check, message, location)

    def info(self, check, message, location=""):
        self.add(INFO, check, message, location)

    def count(self, level):
        return sum(1 for i in self.items if i[0] == level)

    @property
    def ok(self):
        return self.count(ERROR) == 0


# --------------------------------------------------------------------------
# 基础工具
# --------------------------------------------------------------------------

TEXT_EXT = (".cpp", ".cc", ".c", ".h", ".hpp", ".py", ".launch", ".xml",
            ".yaml", ".yml", ".json", ".sh", ".txt", ".md", ".rviz", ".cfg")
SKIP_DIRS = (".git", "build", "devel", "install", "snap", "node_modules",
             "__pycache__", ".venv", ".venv-verify")


def read_text(path):
    try:
        with io.open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    except (IOError, OSError):
        return ""


def rel(root, path):
    try:
        return os.path.relpath(path, root)
    except ValueError:
        return path


def walk_files(root, exts=None):
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        for name in sorted(filenames):
            if exts and not name.endswith(tuple(exts)):
                continue
            yield os.path.join(dirpath, name)


def find_files(root, names):
    for path in walk_files(root, None):
        if os.path.basename(path) in names:
            yield path


# --------------------------------------------------------------------------
# 系统 / 第三方包白名单
# --------------------------------------------------------------------------

SYSTEM_PACKAGES = set("""
roscpp rospy rosbag roslaunch rosclean rosconsole rosgraph rospack rosservice
rostopic rosnode rosmaster rosmsg rossrv rosnode xmlrpcpp
std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs
trajectory_msgs actionlib actionlib_msgs shape_msgs object_recognition_msgs
tf tf2 tf2_ros tf2_geometry_msgs tf2_eigen tf2_msgs tf_conversions eigen_conversions
cv_bridge image_transport image_geometry camera_info_manager compressed_image_transport
pcl_ros pcl_conversions pcl_msgs eigen pcl cmake_modules
mavros mavros_msgs mavlink
message_generation message_runtime genmsg genpy
catkin nodelet nodelet_topic_tools pluginlib class_loader
dynamic_reconfigure rviz rosbag_storage xacro urdf kdl_parser
robot_state_publisher joint_state_publisher imu_filter_madgwick
robot_localization rtabmap_ros rgbd_launch depth_image_proc
realsense2_description realsense2_camera
livox_ros_driver2 livox_interfaces
gazebo_ros gazebo_plugins gazebo_msgs hector_gazebo_plugins
uav_utils pose_utils quadrotor_msgs multi_map_server odom_visualization rviz_plugins
local_sensing map_generator mockamap waypoint_generator fast_lio ego_planner
bspline_opt path_searching plan_env plan_manage traj_utils
decomp_ros_msgs decomp_ros_utils catkin_simple px4ctrl fake_drone drone_detect
rosmsg_tcp_bridge
""".split())

SYSTEM_NODES = {
    ("rviz", "rviz"),
    ("tf2_ros", "static_transform_publisher"),
    ("tf", "static_transform_publisher"),
    ("rosbag", "record"),
    ("rosbag", "play"),
    ("nodelet", "nodelet"),
    ("image_view", "image_view"),
    ("robot_state_publisher", "robot_state_publisher"),
    ("joint_state_publisher", "joint_state_publisher"),
    ("mavros", "mavros_node"),
    ("rasserver", "rasserver"),
}

# 第三方驱动：话题名是运行时拼出来的，单独登记其对外接口
EXTERNAL_INTERFACES = {
    "livox_ros_driver2": {
        "publish": [
            ("/livox/lidar", "livox_ros_driver2/CustomMsg"),
            ("/livox/imu", "sensor_msgs/Imu"),
        ]},
    "realsense2_camera": {
        "publish": [
            ("/camera/color/image_raw", "sensor_msgs/Image"),
            ("/camera/color/camera_info", "sensor_msgs/CameraInfo"),
            ("/camera/aligned_depth_to_color/image_raw", "sensor_msgs/Image"),
            ("/camera/depth/image_rect_raw", "sensor_msgs/Image"),
        ]},
    "mavros": {
        "subscribe": [
            ("/mavros/setpoint_position/local", "geometry_msgs/PoseStamped"),
        ],
        "publish": [
            ("/mavros/local_position/pose", "geometry_msgs/PoseStamped"),
        ]},
}


# --------------------------------------------------------------------------
# 包扫描
# --------------------------------------------------------------------------

class Package(object):
    def __init__(self, name, path):
        self.name = name
        self.path = path
        self.targets = set()
        self.deps = set()
        self.catkin_components = set()
        self.msgs = {}
        self.classes = set()
        self.scripts = set()

    def __repr__(self):
        return "<Package %s>" % self.name


RE_TARGET = re.compile(r"^\s*(?:add_executable|add_library|add_nodelet)\s*\(\s*([\w\-\$\{\}]+)", re.M)
RE_CATKIN_COMPONENT = re.compile(r"find_package\s*\(\s*catkin\s+(?:REQUIRED\s+)?COMPONENTS([^)]*)\)", re.S)
RE_CLASS_DECL = re.compile(r"^\s*(?:class|struct)\s+([A-Z]\w*)", re.M)
RE_SRV = re.compile(r"^\s*[\w\[\]]+\s+(\w+)\s*$")
RE_TYPEDEF = re.compile(r"typedef[^;]*?\b([A-Z]\w*)\s*;", re.S)


class Workspace(object):
    def __init__(self, root, rep):
        self.root = os.path.abspath(root)
        self.report = rep
        self.packages = OrderedDict()
        self.launch_files = []
        self._scan()

    def _scan(self):
        for pkg_xml in find_files(self.root, ("package.xml",)):
            try:
                tree = ET.parse(pkg_xml)
            except ET.ParseError:
                self.report.error("package-deps", "package.xml 解析失败", rel(self.root, pkg_xml))
                continue
            name_el = tree.getroot().find("name")
            if name_el is None or not (name_el.text or "").strip():
                continue
            name = name_el.text.strip()
            pkg = Package(name, os.path.dirname(pkg_xml))
            for dep in tree.getroot():
                tag = dep.tag.split("}")[-1]
                if tag.endswith("depend") and dep.text and dep.text.strip():
                    pkg.deps.add(dep.text.strip())
            cmake = os.path.join(pkg.path, "CMakeLists.txt")
            if os.path.isfile(cmake):
                text = read_text(cmake)
                for target in RE_TARGET.findall(text):
                    pkg.targets.add(target.replace("${PROJECT_NAME}", name))
                for comp in RE_CATKIN_COMPONENT.findall(text):
                    for c in comp.split():
                        pkg.catkin_components.add(c.strip())
            msg_dir = os.path.join(pkg.path, "msg")
            if os.path.isdir(msg_dir):
                for f in os.listdir(msg_dir):
                    if f.endswith(".msg"):
                        pkg.msgs[f[:-4]] = os.path.join(msg_dir, f)
            scr_dir = os.path.join(pkg.path, "scripts")
            if os.path.isdir(scr_dir):
                for f in os.listdir(scr_dir):
                    if f.endswith(".py"):
                        pkg.scripts.add(f[:-3])
            for src in walk_files(pkg.path, (".cpp", ".cc", ".h", ".hpp")):
                text = read_text(src)
                pkg.classes.update(RE_CLASS_DECL.findall(text))
                pkg.classes.update(RE_TYPEDEF.findall(text))
            if name not in self.packages:
                self.packages[name] = pkg
        self.launch_files = list(walk_files(self.root, (".launch",)))
        # 全仓库已知类型（类名 / msg / srv），用于判断 `pkg::Type` 是否真实存在
        self.known_types = set()
        for pkg in self.packages.values():
            self.known_types |= pkg.classes
            self.known_types |= set(pkg.msgs)
            srv_dir = os.path.join(pkg.path, "srv")
            if os.path.isdir(srv_dir):
                for f in os.listdir(srv_dir):
                    if f.endswith(".srv"):
                        self.known_types.add(f[:-4])

    def package_of(self, path):
        path = os.path.abspath(path)
        best = None
        for pkg in self.packages.values():
            if path.startswith(os.path.abspath(pkg.path) + os.sep):
                if best is None or len(pkg.path) > len(best.path):
                    best = pkg
        return best


# --------------------------------------------------------------------------
# roslaunch 解析（含 <include> 递归、<arg> 求值、<remap> 收集）
# --------------------------------------------------------------------------

RE_VAR = re.compile(r"\$\((find|arg|optenv|env|anon|eval)\s+([^)]*)\)")


def norm_topic(name, private_ns=None):
    """把话题名归一化成绝对名。private_ns 用于 '~' 私有名。"""
    name = (name or "").strip()
    if name.startswith("~"):
        base = private_ns or "node"
        name = "/%s/%s" % (base.strip("/"), name[1:])
    if not name.startswith("/"):
        name = "/" + name
    return name


# 主链路实际使用的入口 launch（按优先级；前面的优先，后面的不覆盖已有 remap）
PRIMARY_LAUNCHES = [
    "run_in_sim.launch",        # 实机：EGO-Planner 主入口（odom/cloud 话题在这里定）
    "mapping_mid360.launch",    # 实机：FAST-LIO 里程计
    "msg_MID360.launch",        # 实机：Livox 驱动
]


class LaunchResolver(object):
    """解析 launch 文件树，得到：最终 remap 表、节点清单。"""

    def __init__(self, ws, rep):
        self.ws = ws
        self.rep = rep
        self.remaps = {}
        self.per_entry = OrderedDict()
        self.nodes = []

    def resolve_all(self):
        for path in self.ws.launch_files:
            acc = {}
            self.process(path, {}, 0, acc)
            self.per_entry[path] = acc
        merged = OrderedDict()
        for base in PRIMARY_LAUNCHES:
            for path, acc in self.per_entry.items():
                if os.path.basename(path) == base:
                    for key, value in acc.items():
                        merged.setdefault(key, value)
        if not merged:                                   # 兜底：合并全部
            for acc in self.per_entry.values():
                for key, value in acc.items():
                    merged.setdefault(key, value)
        self.remaps = dict(merged)
        return self

    def subst(self, value, args):
        if not value:
            return value or ""
        result = value

        def repl(match):
            kind, body = match.group(1), match.group(2).strip()
            if kind == "arg":
                return args.get(body, match.group(0))
            if kind == "find":
                pkg_name = body.split("/")[0]
                pkg = self.ws.packages.get(pkg_name)
                if pkg:
                    return pkg.path + body[len(pkg_name):]
                return match.group(0)
            if kind == "optenv":
                parts = body.split(None, 1)
                return os.environ.get(parts[0], parts[1] if len(parts) > 1 else "")
            if kind == "env":
                return os.environ.get(body, "")
            if kind == "anon":
                return "anon"
            return match.group(0)

        for _ in range(10):
            new = RE_VAR.sub(repl, result)
            if new == result:
                break
            result = new
        return result

    def process(self, path, overrides, depth=0, acc=None):
        path = os.path.abspath(path)
        if depth > 12 or not os.path.isfile(path):
            return
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError:
            return
        args = dict(overrides)
        for el in root:
            if el.tag == "arg" and el.get("name"):
                val = el.get("default") if el.get("default") is not None else el.get("value")
                if val is not None:
                    args[el.get("name")] = self.subst(val, args)
        self.walk(root, path, args, depth, acc if acc is not None else {})

    def walk(self, el, path, args, depth, acc=None, private_ns=None):
        if acc is None:
            acc = {}
        for child in list(el):
            tag = child.tag
            if tag == "include":
                inc_args = dict(args)
                frm = child.get("file")
                resolved_file = self.subst(frm or "", args)
                for a in child.findall("arg"):
                    name = a.get("name")
                    val = a.get("value") if a.get("value") is not None else a.get("default")
                    if name and val is not None:
                        inc_args[name] = self.subst(val, args)
                if resolved_file and os.path.isfile(resolved_file):
                    self.process(resolved_file, inc_args, depth + 1, acc)
                continue
            if tag == "node":
                node_name = self.subst(child.get("name") or "", args)
                self.nodes.append({
                    "pkg": child.get("pkg"),
                    "type": child.get("type"),
                    "name": node_name,
                    "ns": child.get("ns") or "",
                    "launch": path,
                })
                self.walk(child, path, args, depth, acc, private_ns=node_name)
                continue
            if tag == "remap":
                frm = norm_topic(self.subst(child.get("from") or "", args), private_ns)
                to = norm_topic(self.subst(child.get("to") or "", args))
                if "(" not in frm and "(" not in to:
                    acc[frm] = to
            self.walk(child, path, args, depth, acc, private_ns=private_ns)


# --------------------------------------------------------------------------
# 检查 1: Python 语法
# --------------------------------------------------------------------------

def check_python_syntax(ws, rep):
    check = "python-syntax"
    n = 0
    for path in walk_files(ws.root, (".py",)):
        n += 1
        try:
            compile(read_text(path), path, "exec")
        except SyntaxError as exc:
            rep.error(check, "语法错误: %s (line %s)" % (exc.msg, exc.lineno),
                      "%s:%s" % (rel(ws.root, path), exc.lineno))
    rep.info(check, "已检查 %d 个 Python 文件" % n)


# --------------------------------------------------------------------------
# 检查 2/3: Launch
# --------------------------------------------------------------------------

def check_launch(ws, rep):
    check_xml, check_sem = "launch-xml", "launch-semantics"
    for path in ws.launch_files:
        rpath = rel(ws.root, path)
        try:
            tree = ET.parse(path)
        except ET.ParseError as exc:
            rep.error(check_xml, "XML 格式错误: %s" % exc, rpath)
            continue
        root = tree.getroot()
        rep.info(check_xml, "OK", rpath)

        declared = set()
        for el in root.iter("arg"):
            if el.get("name"):
                declared.add(el.get("name"))

        used = []
        for el in root.iter():
            for attr, value in el.attrib.items():
                for kind, body in RE_VAR.findall(value or ""):
                    if kind == "arg":
                        used.append((body.strip(), "%s 的 %s" % (el.tag, attr)))
                    elif kind == "find":
                        pkg_name = body.strip().split("/")[0]
                        if pkg_name not in ws.packages and pkg_name not in SYSTEM_PACKAGES:
                            rep.error(check_sem, "$(find %s) 指向不存在的包" % pkg_name, rpath)

        include_arg_ids = set()
        for include in root.iter("include"):
            for child in include.iter("arg"):
                include_arg_ids.add(id(child))
        for el in root.iter("arg"):
            if id(el) in include_arg_ids:
                continue
            if el.get("value") is not None:
                rep.error(check_sem,
                          "顶层 <arg name=\"%s\" value=...> 非法：value 只能用于 <include> 内部，"
                          "这里应写 default=" % el.get("name"), rpath)
        for argname, where in used:
            if argname and argname not in declared:
                rep.error(check_sem, "$(arg %s) 未在本文件声明 (%s)" % (argname, where), rpath)

        counts = defaultdict(int)
        for el in root.iter("arg"):
            if el.get("name") and id(el) not in include_arg_ids:
                if el.get("if") is not None or el.get("unless") is not None:
                    continue          # 条件 arg（if/unless）允许同名多次
                counts[el.get("name")] += 1
        for name, cnt in counts.items():
            if cnt > 1:
                rep.warn(check_sem, "arg \"%s\" 在同一文件内声明了 %d 次" % (name, cnt), rpath)
    rep.info(check_xml, "已检查 %d 个 launch 文件" % len(ws.launch_files))


def check_launch_nodes(ws, rep, resolver):
    """节点可执行体存在性（用解析后的节点清单，支持 ${PROJECT_NAME} 展开）。"""
    check = "launch-semantics"
    seen = set()
    for node in resolver.nodes:
        pkg_name, node_type = node.get("pkg"), node.get("type")
        if not pkg_name or not node_type:
            continue
        key = (pkg_name, node_type, rel(ws.root, node["launch"]))
        if key in seen:
            continue
        seen.add(key)
        if pkg_name not in ws.packages:
            if pkg_name not in SYSTEM_PACKAGES:
                rep.error(check, "节点引用了不存在的包: %s" % pkg_name, rel(ws.root, node["launch"]))
            continue
        pkg = ws.packages[pkg_name]
        if node_type in pkg.targets or node_type in pkg.scripts:
            continue
        candidates = [os.path.join(pkg.path, "scripts", node_type),
                      os.path.join(pkg.path, "nodes", node_type),
                      os.path.join(pkg.path, "src", node_type + ".cpp")]
        if any(os.path.exists(c) for c in candidates):
            continue
        rep.error(check, "节点 %s/%s 在 %s 的 CMakeLists 中没有对应可执行目标"
                  % (pkg_name, node_type, pkg_name), rel(ws.root, node["launch"]))
    rep.info(check, "已校验 %d 个节点声明" % len(seen))


# --------------------------------------------------------------------------
# 检查 4: 包与依赖
# --------------------------------------------------------------------------

def check_packages(ws, rep):
    check = "package-deps"
    for pkg in ws.packages.values():
        rp = rel(ws.root, pkg.path)
        cmake = os.path.join(pkg.path, "CMakeLists.txt")
        if not os.path.isfile(cmake):
            rep.warn(check, "缺少 CMakeLists.txt", rp)
            continue
        text = read_text(cmake)
        lowered = text.lower()
        if "cmake_minimum_required" not in lowered:
            rep.warn(check, "CMakeLists.txt 缺少 cmake_minimum_required", rp)
        if "catkin_package" not in lowered:
            rep.warn(check, "CMakeLists.txt 缺少 catkin_package()", rp)
        for comp in sorted(pkg.catkin_components):
            if comp in ws.packages and comp not in pkg.deps:
                rep.error(check, "CMakeLists 依赖 %s，但 package.xml 没有声明（会导致 catkin "
                                 "编译顺序/找不到包）" % comp, rp)
        for src in walk_files(pkg.path, (".cpp", ".cc", ".h", ".hpp")):
            for inc in set(re.findall(r"#include\s+[\"<]([\w\-]+)/", read_text(src))):
                if inc in ws.packages and inc != pkg.name and inc not in pkg.deps:
                    rep.warn(check, "源码 #include <%s/...> 但 package.xml 未声明依赖" % inc,
                             rel(ws.root, src))
    rep.info(check, "已校验 %d 个包的依赖声明" % len(ws.packages))


# --------------------------------------------------------------------------
# 检查 5: 消息引用
# --------------------------------------------------------------------------

def check_msg_refs(ws, rep):
    check = "msg-refs"
    msg_pkgs = dict((n, p) for n, p in ws.packages.items() if p.msgs)
    for path in walk_files(ws.root, (".cpp", ".h", ".hpp", ".cc", ".py")):
        rpath = rel(ws.root, path)
        text = read_text(path)
        for m in re.finditer(r"#include\s+[\"<]([\w\-]+)/(\w+)\.h[\">]", text):
            pkg_name, header = m.group(1), m.group(2)
            if pkg_name not in ws.packages:
                continue
            pkg = ws.packages[pkg_name]
            # 普通头文件（包自己的 include 目录下）优先
            if os.path.isfile(os.path.join(pkg.path, "include", pkg_name, header + ".h")):
                continue
            if header in pkg.classes:
                continue
            srv_dir = os.path.join(pkg.path, "srv")
            if os.path.isdir(srv_dir) and header + ".srv" in os.listdir(srv_dir):
                continue                      # 由 .srv 生成的头文件
            if pkg.msgs and header not in pkg.msgs:
                rep.error(check, "#include <%s/%s.h>：%s 下既没有该头文件，也没有 msg/%s.msg"
                          % (pkg_name, header, pkg_name, header), rpath)
        for m in re.finditer(r"\b(\w+)::(\w+)\b", text):
            pkg_name, typename = m.group(1), m.group(2)
            if pkg_name not in msg_pkgs:
                continue
            pkg = msg_pkgs[pkg_name]
            if not typename[:1].isupper() or typename in pkg.msgs:
                continue
            if typename in ws.known_types or typename in pkg.targets:
                continue
            if typename.endswith(("Ptr", "ConstPtr", "Publisher", "Subscriber", "NodeHandle")):
                continue
            rep.warn(check, "使用了 %s::%s，但 %s 下既无该 msg 也无该类定义"
                     % (pkg_name, typename, pkg_name), rpath)
    rep.info(check, "已校验 %d 个消息包的类型引用" % len(msg_pkgs))


# --------------------------------------------------------------------------
# 话题索引
# --------------------------------------------------------------------------

RE_CPP_CALL = re.compile(
    r"(\w+)\s*\.\s*(advertise|subscribe)\s*(?:<\s*([A-Za-z_][\w:]*)\s*>)?\s*"
    r"\(\s*(?:\"([^\"]+)\"|(\w+))", re.S)
RE_NODE_HANDLE_PRIVATE = re.compile(r"ros::NodeHandle\s+(\w+)\s*\(\s*\"~")
RE_NODE_HANDLE_DECL = re.compile(r"ros::NodeHandle\s+(\w+)")
RE_ROS_INIT = re.compile(r"ros::init\s*\([^;]*?\"([\w/]+)\"")
RE_PARAM_STR = re.compile(
    r"\.param\s*<\s*(?:std::)?string\s*>\s*\(\s*\"([^\"]+)\"\s*,\s*(\w+)\s*,\s*\"([^\"]*)\"",
    re.S)
RE_PY_PARAM = re.compile(
    r"(?:self\.)?(\w+)\s*=\s*rospy\.get_param\(\s*['\"]([^'\"]+)['\"]\s*,\s*['\"]([^'\"]+)['\"]")
RE_PY_CALL = re.compile(
    r"rospy\.(Publisher|Subscriber)\(\s*(?:['\"]([^'\"]+)['\"]|(?:self\.)?(\w+))\s*,"
    r"\s*([A-Za-z_][\w.]*)", re.S)
RE_PY_IMPORT = re.compile(r"from\s+([\w.]+)\.msg\s+import\s+([^\n#]+)")


def cpp_type_short(cpp_type):
    return cpp_type.replace("::", "/")


class TopicIndex(object):
    def __init__(self):
        self.pub = defaultdict(set)
        self.sub = defaultdict(set)

    def add_pub(self, topic, pkg, mtype):
        self.pub[self._norm(topic)].add((pkg, mtype or ""))

    def add_sub(self, topic, pkg, mtype):
        self.sub[self._norm(topic)].add((pkg, mtype or ""))

    @staticmethod
    def _norm(topic):
        return re.sub(r"/+", "/", topic)

    def publishers(self, topic):
        return sorted(self.pub.get(topic, ()))

    def subscribers(self, topic):
        return sorted(self.sub.get(topic, ()))

    def resolve(self, remaps):
        for table in (self.pub, self.sub):
            for src, dst in remaps.items():
                if src in table:
                    table[dst] |= table.pop(src)


def python_type_aliases(text):
    aliases = {}
    for module, names in RE_PY_IMPORT.findall(text):
        for raw in names.replace("(", " ").replace(")", " ").split(","):
            raw = raw.strip()
            if not raw:
                continue
            alias = raw.split(" as ")[-1].strip()
            origin = raw.split(" as ")[0].strip()
            if alias:
                aliases[alias] = "%s/%s" % (module, origin)
    return aliases


def scan_cpp_file(text):
    """返回 ([(kind, topic, type)], node_name)。kind: 'pub'/'sub'。"""
    init = RE_ROS_INIT.search(text)
    node_name = init.group(1).strip("/") if init else None
    private_handles = set(RE_NODE_HANDLE_PRIVATE.findall(text))
    var_topic = dict((var, default) for _, var, default in RE_PARAM_STR.findall(text))
    # 也支持 std::string EGO_TOPIC = "/planning/pos_cmd"; 这种直接赋字面量的写法
    for var, literal in re.findall(r'(?:std::)?string\s+(\w+)\s*=\s*"([^"]*)"', text):
        var_topic.setdefault(var, literal)
    found = []
    for handle, method, ctype, literal, var in RE_CPP_CALL.findall(text):
        topic = literal or var_topic.get(var)
        if not topic:
            continue
        if topic.startswith("~"):
            topic = "/%s/%s" % (node_name or "node", topic[1:])
        elif not topic.startswith("/"):
            base = "/%s" % node_name if (handle in private_handles and node_name) else "/"
            topic = base.rstrip("/") + "/" + topic
        kind = "pub" if method == "advertise" else "sub"
        found.append((kind, topic, cpp_type_short(ctype) if ctype else None))
    return found, node_name


def scan_sources(ws):
    idx = TopicIndex()
    for pkg in ws.packages.values():
        for path in walk_files(pkg.path, (".cpp", ".cc", ".h", ".hpp")):
            for kind, topic, mtype in scan_cpp_file(read_text(path))[0]:
                if kind == "pub":
                    idx.add_pub(topic, pkg.name, mtype)
                else:
                    idx.add_sub(topic, pkg.name, mtype)
        for path in walk_files(pkg.path, (".py",)):
            text = read_text(path)
            aliases = python_type_aliases(text)
            var_topic = {}
            for var, param, default in RE_PY_PARAM.findall(text):
                var_topic[var] = default
            for kind, literal, var, mtype in RE_PY_CALL.findall(text):
                topic = literal or var_topic.get(var)
                if not topic:
                    continue
                mtype = aliases.get(mtype, mtype)
                if kind == "Publisher":
                    idx.add_pub(topic, pkg.name, mtype)
                else:
                    idx.add_sub(topic, pkg.name, mtype)
    for name, iface in EXTERNAL_INTERFACES.items():
        for topic, mtype in iface.get("publish", []):
            idx.add_pub(topic, name, mtype)
        for topic, mtype in iface.get("subscribe", []):
            idx.add_sub(topic, name, mtype)
    return idx


# --------------------------------------------------------------------------
# 检查 6: 硬编码路径
# --------------------------------------------------------------------------

RE_ABS_HOME = re.compile(r"(?<![\w.])/(?:home|Users)/[A-Za-z0-9_.\-]+")


def check_hardcoded_paths(ws, rep):
    check = "hardcoded-paths"
    hits = 0
    for path in walk_files(ws.root, (".cpp", ".cc", ".h", ".hpp", ".py", ".launch", ".sh", ".yaml")):
        rpath = rel(ws.root, path)
        for lineno, line in enumerate(read_text(path).splitlines(), 1):
            for m in RE_ABS_HOME.finditer(line):
                if "/home/" in line and "/home/" in line and "example" in line:
                    continue
                hits += 1
                rep.error(check, "硬编码绝对路径 %s（换机器即失效）" % m.group(0),
                          "%s:%d" % (rpath, lineno))
    if hits == 0:
        rep.info(check, "未发现硬编码的家目录绝对路径")


# --------------------------------------------------------------------------
# 检查 7: 资源与配置
# --------------------------------------------------------------------------

def check_assets(ws, rep):
    check = "assets-config"
    models = list(walk_files(ws.root, (".pt", ".onnx")))
    if not models:
        rep.error(check, "没有找到 YOLO 权重文件(.pt/.onnx)，视觉检测逻辑无法运行")
    for p in models:
        rep.info(check, "模型文件 %s (%.1f MB)" % (rel(ws.root, p), os.path.getsize(p) / 1048576.0))
    if os.path.isfile(os.path.join(ws.root, "mav.parm")):
        rep.info(check, "PX4 参数快照 mav.parm 存在")

    livox_dir = os.path.join(ws.root, "ws_livox", "src", "livox_ros_driver2")
    launch = os.path.join(livox_dir, "launch_ROS1", "msg_MID360.launch")
    if os.path.isfile(launch):
        m = re.search(r'<arg name="xfer_format" default="(\d+)"', read_text(launch))
        xfer = m.group(1) if m else None
        if xfer is None:
            rep.warn(check, "msg_MID360.launch 未找到 xfer_format")
        elif xfer != "1":
            rep.error(check, "xfer_format=%s，而 FAST-LIO 的 lidar_type=1 需要 CustomMsg"
                             "(xfer_format=1)" % xfer)
        else:
            rep.info(check, "livox xfer_format=1 与 FAST-LIO lidar_type=1 匹配")
    cfg = os.path.join(livox_dir, "config", "MID360_config.json")
    if os.path.isfile(cfg):
        try:
            data = json.loads(read_text(cfg))
            lidar_ip = data["lidar_configs"][0]["ip"]
            host_ip = data["MID360"]["host_net_info"]["point_data_ip"]
            if lidar_ip.split(".")[:3] != host_ip.split(".")[:3]:
                rep.warn(check, "雷达 IP %s 与本机 IP %s 不在同一网段" % (lidar_ip, host_ip))
            else:
                rep.info(check, "雷达网段一致: lidar=%s host=%s" % (lidar_ip, host_ip))
        except (KeyError, IndexError, ValueError) as exc:
            rep.error(check, "MID360_config.json 解析失败: %s" % exc)

    must = [
        "ws_fastlio/src/FAST_LIO/config/mid360.yaml",
        "ws_fastlio/src/FAST_LIO/launch/mapping_mid360.launch",
        "ws_livox/src/livox_ros_driver2/launch_ROS1/msg_MID360.launch",
        "ego_planner_ws/src/ego-planner/src/planner/plan_manage/launch/run_in_sim.launch",
        "detect_ws/src/box_detector/scripts/yolo_center.py",
        "detect_ws/src/box_detector/best.pt",
    ]
    for m in must:
        if not os.path.exists(os.path.join(ws.root, m)):
            rep.error(check, "关键文件缺失: %s" % m)


# --------------------------------------------------------------------------
# 检查 8: 话题链路
# --------------------------------------------------------------------------

MISSION_CHAIN = [
    ("/livox/lidar",                    "Livox MID-360 点云",        True,  True,  None),
    ("/livox/imu",                      "Livox 内置 IMU",            True,  True,  "sensor_msgs/Imu"),
    ("/Odometry",                       "FAST-LIO 里程计",           True,  True,  "nav_msgs/Odometry"),
    ("/cloud_registered",               "FAST-LIO 注册点云",         True,  True,  "sensor_msgs/PointCloud2"),
    ("/planning/bspline",               "EGO-Planner 轨迹",          True,  True,  None),
    ("/planning/pos_cmd",               "轨迹服务器位置指令",         True,  True,  "quadrotor_msgs/PositionCommand"),
    ("/mavros/setpoint_position/local", "MAVROS 位置指令",           True,  True,  "geometry_msgs/PoseStamped"),
    ("/move_base_simple/goal",          "目标点(RViz / 视觉)",       True,  True,  "geometry_msgs/PoseStamped"),
    ("/box_data",                       "YOLO 检测框像素坐标",       True,  True,  "std_msgs/Int32MultiArray"),
    ("/camera/color/image_raw",         "RealSense 彩色图像",        True,  True,  "sensor_msgs/Image"),
]

# 允许"仓库内无发布者"的外部话题（由硬件驱动/其它工作区提供）
AZENV_EXTERNAL_OK = {"/robot_description", "/rosout", "/clock", "/tf", "/tf_static"}


def check_topic_chain(ws, rep, resolver):
    check = "topic-chain"
    idx = scan_sources(ws)
    idx.resolve(resolver.remaps)

    for topic, desc, need_pub, need_sub, want in MISSION_CHAIN:
        pubs, subs = idx.publishers(topic), idx.subscribers(topic)
        types = set(t for (_, t) in pubs if t)
        if need_pub and not pubs:
            rep.error(check, "%s 缺少发布者: %s" % (desc, topic))
        if need_sub and not subs:
            rep.error(check, "%s 缺少订阅者: %s" % (desc, topic))
        if want and types and want not in types:
            rep.error(check, "%s 类型不匹配: %s 期望 %s，实际 %s"
                      % (desc, topic, want, ",".join(sorted(types))))
        if pubs and subs:
            rep.info(check, "✔ %-32s %-22s %s -> %s" % (
                topic, desc,
                ",".join(sorted(set(p[0] for p in pubs))),
                ",".join(sorted(set(s[0] for s in subs)))))

    for topic, pubs in idx.pub.items():
        types = set(t for (_, t) in pubs if t)
        if len(types) > 1:
            rep.warn(check, "话题 %s 存在多种消息类型: %s" % (topic, ", ".join(sorted(types))))
    for topic, subs in idx.sub.items():
        if topic in idx.pub or topic in AZENV_EXTERNAL_OK:
            continue
        rep.info(check, "话题 %s 有订阅者(%s)，仓库内无发布者（应由外部系统提供）"
                 % (topic, ",".join(sorted(set(s[0] for s in subs)))))
    return idx


# --------------------------------------------------------------------------
# 输出
# --------------------------------------------------------------------------

def render_console(ws, rep, verbose=False):
    out = ["", "=" * 82,
           " Autofly 逻辑校验  |  %s" % ws.root,
           "=" * 82]
    for check, entry in rep.checks.items():
        status = "FAIL" if entry["error"] else ("WARN" if entry["warn"] else "PASS")
        out.append("  [%-4s] %-22s error=%-3d warn=%-3d info=%d"
                   % (status, check, entry["error"], entry["warn"], entry["info"]))
    out.append("-" * 82)
    for level, check, message, location in rep.items:
        if level == INFO and not verbose:
            continue
        loc = "  (%s)" % location if location else ""
        out.append("  %-5s %-18s %s%s" % (level, check, message, loc))
    out.append("-" * 82)
    out.append("  合计: ERROR=%d  WARN=%d  ->  %s"
               % (rep.count(ERROR), rep.count(WARN),
                  "逻辑校验通过 ✅" if rep.ok else "存在阻塞问题 ❌"))
    out.append("")
    return "\n".join(out)


def render_markdown(ws, rep, idx):
    lines = ["# 逻辑验证报告", "",
             "> 由 `tools/verify_logic.py` 自动生成，生成时间：%s" % time.strftime("%Y-%m-%d %H:%M:%S"),
             "",
             "校验对象：本仓库全部源码 / launch / CMakeLists / package.xml。",
             "校验方式：静态解析 + roslaunch include/arg/remap 展开 + 话题闭环推导（不依赖 ROS 与硬件）。",
             "", "## 总结论", ""]
    if rep.ok:
        lines.append("**✅ 全部通过**：ERROR = 0，WARN = %d" % rep.count(WARN))
    else:
        lines.append("**❌ 未通过**：ERROR = %d，WARN = %d" % (rep.count(ERROR), rep.count(WARN)))
    lines += ["", "## 分项结果", "", "| 检查项 | 结果 | ERROR | WARN |", "| --- | --- | --- | --- |"]
    for check, entry in rep.checks.items():
        status = "FAIL" if entry["error"] else ("WARN" if entry["warn"] else "PASS")
        lines.append("| %s | %s | %d | %d |" % (check, status, entry["error"], entry["warn"]))
    lines += ["", "## 主链路话题闭环", "",
              "| 话题 | 含义 | 发布者 | 订阅者 | 结论 |", "| --- | --- | --- | --- | --- |"]
    for topic, desc, need_pub, need_sub, _want in MISSION_CHAIN:
        pubs = sorted(set(p[0] for p in idx.publishers(topic)))
        subs = sorted(set(s[0] for s in idx.subscribers(topic)))
        ok = bool(pubs or not need_pub) and bool(subs or not need_sub)
        lines.append("| `%s` | %s | %s | %s | %s |"
                     % (topic, desc, ", ".join(pubs) or "—", ", ".join(subs) or "—",
                        "✅" if ok else "❌"))
    if not rep.ok:
        lines += ["", "## 问题明细（ERROR）", ""]
        for level, check, message, location in rep.items:
            if level != ERROR:
                continue
            lines.append("- **%s** [%s] %s%s" % (level, check, message,
                                                " `%s`" % location if location else ""))
    lines.append("")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Autofly 离线逻辑校验器")
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--repo", default=os.path.dirname(here), help="仓库根目录")
    ap.add_argument("--report", default="docs/VERIFICATION.md", help="Markdown 报告输出路径")
    ap.add_argument("-v", "--verbose", action="store_true", help="打印 INFO 级明细")
    args = ap.parse_args(argv)

    rep = Report()
    ws = Workspace(args.repo, rep)
    resolver = LaunchResolver(ws, rep).resolve_all()

    check_python_syntax(ws, rep)
    check_launch(ws, rep)
    check_launch_nodes(ws, rep, resolver)
    check_packages(ws, rep)
    check_msg_refs(ws, rep)
    check_hardcoded_paths(ws, rep)
    check_assets(ws, rep)
    idx = check_topic_chain(ws, rep, resolver)

    sys.stdout.write(render_console(ws, rep, args.verbose))

    if args.report:
        path = args.report
        if not os.path.isabs(path):
            path = os.path.join(args.repo, path)
        if not os.path.isdir(os.path.dirname(path)):
            os.makedirs(os.path.dirname(path))
        with io.open(path, "w", encoding="utf-8") as f:
            f.write(render_markdown(ws, rep, idx))
        sys.stdout.write("  报告已写入: %s\n\n" % rel(ws.root, path))

    return 0 if rep.ok else 1


if __name__ == "__main__":
    sys.exit(main())
