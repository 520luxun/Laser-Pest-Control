# Carmer — 树莓害虫激光检测追踪系统

> 嵌入式代码演进: ESP32S3 原型 → ESP32+STM32 → STM32+K230D
> 当前版本: **Carmer/** | 历史版本: **archive/**

---

## 目录结构

```
Long-term Code/
├── README.md                     ← 本文件
│
├── Carmer/                       ★ v6 — 当前活跃版本
│   ├── STM32F407/                主控固件 (tracker, pid, protocol...)
│   ├── K230D/                    AI 视觉 (YOLOv5n, models, deploy...)
│   ├── ESP32S3/                  备选主控
│   ├── tools/                    Python 工具链
│   ├── docs/                     项目文档
│   └── Materials/                硬件参考
│
└── archive/                      历史版本 (v1→v5)
    ├── test1-esp32s3-proto/      ESP32S3 原型
    ├── test2-esp32s3-dual-uart/  ESP32S3 双串口
    ├── test3-esp32-stm32-comm/   ESP32+STM32 芯片间通信
    ├── test4-add-yolo-ai/        引入 YOLO AI (PC端)
    └── test5-k230d-migration/    K230D 替代 PC YOLO
```

---

## 项目演进

| 版本 | 芯片 | 关键变化 |
|------|------|----------|
| v1 `test1` | ESP32S3 | 最早原型, ESP-IDF 单芯片 |
| v2 `test2` | ESP32S3 | 双串口通信 (UART1+2) |
| v3 `test3` | ESP32S3 + STM32 | 双芯片 UART 通信 |
| v4 `test4` | ESP32S3 + STM32 + PC | YOLO AI 检测 (PC端) |
| v5 `test5` | ESP32S3 + STM32 + K230D | K230D 嵌入式 AI |
| v6 **`Carmer`** | **STM32 + K230D** | ★ 完整追踪+激光安全门控 |

### 架构演进图

```
v1-v2:   ESP32S3 (单体)
v3:      ESP32S3 ←UART→ STM32
v4:      ESP32S3 ←UART→ STM32 ←UART→ PC(YOLO)
v5:      ESP32S3 ←UART→ STM32 ←UART→ K230D
v6:      K230D ←UART→ STM32(主控) → 云台+激光
              ↑ ESP32S3 备选
```

---

## 快速链接

- [Carmer 根 README](Carmer/README.md)
- [K230D 目录说明](Carmer/K230D/README.md)
- [K230D 部署文档](Carmer/K230D/deploy/insect/INSECT_DEPLOY.md)
- [STM32 核心固件](Carmer/STM32F407/1-3/USER/)
