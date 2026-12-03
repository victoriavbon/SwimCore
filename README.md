
# SwimCore (`SWM-S3-ICM-R10`) — Rev 1.0

Dispositivo *wearable* compacto diseñado para el monitoreo y conteo automático de vueltas en natación. Desarrollado como proyecto final de la materia **Diseño de PCBs** en la **Universidad Anáhuac Querétaro**.

> **[📖 Ver Documentación Completa en la Wiki del Proyecto](https://github.com/victoriavbon/SwimCore/wiki)**

---

## Prototipo Físico (Rev 1.0)

| Vista Frontal (Top — SMD, OLED y Sensor) | Vista Trasera (Bottom — XIAO ESP32-S3 y Alimentación) |
| :---: | :---: |
| ![SwimCore PCB Top](https://raw.githubusercontent.com/victoriavbon/SwimCore/main/Images/pcb_assembled_top.jpeg) | ![SwimCore PCB Bottom](https://raw.githubusercontent.com/victoriavbon/SwimCore/main/Images/pcb_assembled_bottom.jpeg) |

---
## Demostración de funcionamiento
https://github.com/user-attachments/assets/f40a49a0-d312-4148-a2ab-2b668dccf6d0

---

## Especificaciones Técnicas

* **Microcontrolador:** Seeed Studio **XIAO ESP32-S3** (Xtensa Dual-Core LX7, USB-C)
* **Sensor Inercial (IMU):** TDK InvenSense **ICM-42670-P** (6 ejes, I²C `0x68` + interrupción `INT1` en `D2`)
* **Pantalla:** OLED 0.96" monocromática 128 × 64 (**HS96L03W2C03**, I²C `0x3C`)
* **Retroalimentación Háptica:** Motor vibrador plano tipo moneda de 8 mm (3 V) controlado por transistor NPN **MMBT2222A** (`D3`) y protección *flyback* **1N4148W**
* **Alimentación:** Batería LiPo 3.7 V · 130 mAh (0.48 Wh) + módulo cargador **TP4056 USB-C** + monitoreo ADC mediante divisor 100 kΩ / 100 kΩ (`D1`)
* **Dimensiones de PCB:** 46 × 29 mm · 2 capas · Tecnología mixta (SMD 1206 / SOT-23 / SOD-123 / LGA-14 + THT)

---

## Estructura del Repositorio

* **[`Wiki`](https://github.com/victoriavbon/SwimCore/wiki):** Manual de usuario, guía de inicio rápido, diagrama de bloques, árbol de potencia, pinout y BOM detallado.
* **[`HW_Package/Schematic/`](https://github.com/victoriavbon/SwimCore/blob/main/HW_Package/Schematic/SwimCore_Schematic.pdf):** Esquemático completo Rev 1.0 en PDF y reporte de capas.
* **[`HW_Package/BOM/`](https://github.com/victoriavbon/SwimCore/blob/main/HW_Package/BOM/SwimCore_BOM.BomDoc):** Lista de materiales generada en Altium Designer (`.BomDoc`).
* **[`HW_Package/Gerber/`](https://github.com/victoriavbon/SwimCore/blob/main/HW_Package/Gerber/SwimCore_GerberFiles.zip):** Archivos Gerber de fabricación, taladros NC Drill y reporte DRC.
* **[`Firmware/`](https://github.com/victoriavbon/SwimCore/tree/main/Firmware):** Código fuente del microcontrolador (arquitectura no bloqueante con filtrado de vibración del motor).

---

## Autora

* **Victoria Valenzuela Bon** — Ingeniería Mecatrónica, Universidad Anáhuac Querétaro
