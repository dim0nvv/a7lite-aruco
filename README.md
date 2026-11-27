# Аппаратный детектор ArUco на Artix-7

MicroPhase A7-Lite с XC7A35T принимает по Ethernet кадры GRAY8 размером 124×124. Детектор на SystemVerilog распознаёт маркеры DICT_4X4_50 и возвращает через UART идентификатор и четыре угла в формате Q8.8. Программа на ПК показывает контур поверх соответствующего кадра камеры.

В десятиминутном испытании v4 обработала 25 307 кадров без потерь и ошибок CRC. Средняя скорость составила 42,18 кадра/с. Для карточки ID 7 со стороной от 30 пикселей ошибка углов P95 составила 1,16 пикселя на 50 размеченных кадрах. [Результаты испытания](reports/aruco-corners-v4/README.md)

## Запуск на Windows

1. Соедините плату с ПК по Ethernet и USB UART, подключите JTAG и питание. Для автоматического выбора интерфейса нужен один активный проводной Ethernet и один адаптер CH340. В испытании использовали USB-камеру Razer Kiyo как камеру с индексом 0.
2. В Vivado Hardware Manager выберите XC7A35T, нажмите **Program Device** и укажите [прошивку v4](firmware/a7lite_aruco_v4.bit). После отключения питания конфигурацию через JTAG нужно загрузить снова.
3. В PowerShell из корня репозитория подготовьте Python 3.10 и запустите окно.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
& ".\ArUco Live.cmd"
```

Для следующих запусков достаточно дважды щёлкнуть **ArUco Live.cmd**. Зелёный контур показывает границы маркера, оранжевая точка отмечает первый угол. Клавиша Esc освобождает камеру и порт.

## Пересборка и проверка

Сборка проверена в Vivado 2026.1 для кристалла `xc7a35tfgg484-2` и разводки A7-Lite R1.1. Из командной оболочки Vivado выполните:

```powershell
vivado -mode batch -source scripts/build_aruco.tcl -tclargs v4
```

Проект Vivado создаётся в `build/aruco-v4-release/project/`, готовая прошивка записывается в `firmware/`. Для проверки протокола достаточно Python. Сквозной тест Ethernet → RTL → UART дополнительно использует Icarus Verilog с программами `iverilog` и `vvp` в PATH.

```powershell
.\.venv\Scripts\python.exe aruco/test_protocol.py
.\.venv\Scripts\python.exe scripts/test_aruco_integration.py --version v4
```
