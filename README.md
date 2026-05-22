# 仓储无人机路径规划系统

室内仓储高频盘点无人机的多模块路径规划系统。

## 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                     系统架构                                  │
├─────────────────────────────────────────────────────────────┤
│                                                              │
│  ┌──────────────┐     WebSocket     ┌──────────────────┐    │
│  │  React 大屏   │ ◄──────────────► │  Python 网关      │    │
│  │  (可视化)      │   ws://:8765    │  (ROS Bridge)     │    │
│  └──────────────┘                   └────────┬─────────┘    │
│                                              │               │
│                                     ROS 消息 / 进程调用       │
│                                              │               │
│                                     ┌────────▼─────────┐    │
│                                     │  C++ 规划引擎      │    │
│                                     │  (A*/D* 算法)    │    │
│                                     └──────────────────┘    │
│                                                              │
└─────────────────────────────────────────────────────────────┘
```

## 模块说明

### 1. C++ 核心规划引擎 (`planner_engine/`)

基于栅格地图的三维路径规划引擎，支持 A* 和 D* 算法。

**核心功能：**
- 三维栅格地图构建（支持障碍物膨胀）
- A* 算法路径搜索（启发式加权）
- D* Lite 动态重规划
- 仓库货架障碍物自动生成
- 盘点航点序列生成

**构建：**
```bash
cd planner_engine
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

**运行测试：**
```bash
./build/planner_demo          # 运行演示
./build/tests/test_planner    # 运行单元测试
```

**API 示例：**
```cpp
#include "planner_engine/planner.h"

PathPlanner planner(PlannerType::ASTAR, 0.1, 0.15);

BoundingBox bounds{{0,0,0}, {30,20,5}};
planner.setBounds(bounds);

auto shelves = planner.generateShelfObstacles(
    30.0, 20.0, 5.0, 5, 6, 3.0, 1.5, 1.5
);
planner.loadObstacles(shelves);

PlanningResult result = planner.plan({1,1,2}, {28,18,2});
```

### 2. Python ROS 网关 (`ros_gateway/`)

连接 C++ 规划引擎与 ROS 生态系统的中间件。

**核心功能：**
- PlannerClient: 调用 C++ 引擎（支持纯 Python 回退）
- ROSPublisher: 发布航点轨迹到 ROS 话题
- TelemetrySubscriber: 订阅无人机遥测数据
- WebSocketServer: 实时数据流推送到前端

**安装依赖：**
```bash
cd ros_gateway
pip install -r requirements.txt
```

**运行：**
```bash
# 演示模式
python -m gateway.main --demo

# 指定算法
python -m gateway.main --planner dstar

# 自定义端口
python -m gateway.main --ws-port 9000
```

**配置文件：** `config/warehouse_config.yaml`

### 3. React 可视化大屏 (`web_dashboard/`)

实时监控无人机状态和仓库布局。

**核心功能：**
- 仓库平面图可视化（货架、航点、路径）
- 实时无人机位置追踪
- 遥测数据面板（电量、信号、温度）
- 航点列表和执行进度
- 控制面板（规划、执行、停止）

**安装依赖：**
```bash
cd web_dashboard
npm install
```

**运行：**
```bash
npm run dev    # 开发服务器
npm run build  # 生产构建
```

**访问：** http://localhost:3000

## 快速开始

### 一键构建
```bash
./build.sh
```

### 一键运行
```bash
./run.sh
```

### 手动启动

终端 1 - C++ 引擎:
```bash
cd planner_engine/build
./planner_demo
```

终端 2 - Python 网关:
```bash
cd ros_gateway
python -m gateway.main --demo
```

终端 3 - 前端大屏:
```bash
cd web_dashboard
npm run dev
```

## 技术栈

| 模块 | 技术 | 版本 |
|------|------|------|
| 规划引擎 | C++, CMake | C++17 |
| 网关 | Python, WebSocket, ROS | Python 3.8+ |
| 前端 | React, Vite, TailwindCSS | React 18 |

## 目录结构

```
m2/
├── planner_engine/          # C++ 核心规划引擎
│   ├── include/             # 头文件
│   │   └── planner_engine/
│   │       ├── types.h      # 数据类型
│   │       ├── grid_map.h   # 栅格地图
│   │       ├── astar.h      # A* 算法
│   │       ├── dstar.h      # D* 算法
│   │       └── planner.h    # 规划器接口
│   ├── src/                 # 实现
│   ├── tests/               # 单元测试
│   └── CMakeLists.txt
├── ros_gateway/             # Python ROS 网关
│   ├── gateway/
│   │   ├── planner_client.py
│   │   ├── ros_publisher.py
│   │   ├── telemetry_subscriber.py
│   │   ├── websocket_server.py
│   │   └── main.py
│   ├── config/
│   │   └── warehouse_config.yaml
│   └── requirements.txt
├── web_dashboard/           # React 前端
│   ├── src/
│   │   ├── components/
│   │   │   ├── WarehouseMap.jsx
│   │   │   ├── TelemetryPanel.jsx
│   │   │   ├── PathList.jsx
│   │   │   └── ControlPanel.jsx
│   │   ├── hooks/
│   │   │   └── useWebSocket.js
│   │   ├── App.jsx
│   │   └── main.jsx
│   ├── package.json
│   └── vite.config.js
├── build.sh                 # 构建脚本
└── run.sh                   # 运行脚本
```

## 通信协议

### WebSocket 消息格式

**服务端推送:**
```json
{
  "type": "drone_position | telemetry | waypoints | progress | warehouse",
  "data": { ... },
  "timestamp": 1234567890.123
}
```

**客户端请求:**
```json
{
  "type": "request_state | command",
  "data": { ... }
}
```

## License

MIT
