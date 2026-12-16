# fpv_coursework_2026

Курсовий проєкт з дисципліни «Програмно-апаратне забезпечення систем рухомих об'єктів».
Яремчук Станіслав, група ІР-34. Варіант 53.

## Використане програмне забезпечення

| Компонент | Версія |
|---|---|
| Ubuntu | 22.04 LTS (Jammy Jellyfish, ARM64) |
| ROS 2 | Humble |
| Gazebo Harmonic | 8.15.0 |
| ArduPilot SITL | 4.6.0 |
| Cartographer ROS (SLAM) | 2.0.9002 |
| Python | 3.10.12 |

## Індивідуальне завдання

| Параметр | Значення |
|---|---|
| Маршрут | R11 (точки на стіні мінімально зсунуто) |
| Алгоритм | D - Дейкстра, 8 сусідів, h = 0 |
| Безпечний відступ | 0.6 м (досліджується 0.5 / 0.6 / 0.7) |
| Гранична швидкість | 0.5 м/с |
| Допуск досягнення точки | 0.20 м |

## Збірка

1. Завантажити код у робочий простір ROS 2:

```bash
mkdir -p ~/fpv_labs/src
cd ~/fpv_labs/src
git clone https://github.com/StasYaremchuk/fpv_coursework_2026.git fpv_course
```

2. Підключити ROS 2 та ArduPilot і зібрати пакет:

```bash
cd ~/fpv_labs
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
colcon build
```

## Запуск

Термінал 1 - Gazebo, ArduPilot, Cartographer і RViz:

```bash
~/fpv_labs/src/fpv_course/scripts/start_simulation.sh
```

Термінал 2, коли з'явилась карта (аргумент - назва запуску):

```bash
~/fpv_labs/src/fpv_course/scripts/start_mission.sh flight1
```

Експеримент з іншим безпечним відступом:

```bash
~/fpv_labs/src/fpv_course/scripts/start_mission.sh exp_margin_05 -p safety_margin:=0.5
```

Результати польоту зберігаються в `~/fpv_results/`.

## Перешкоди

Статична - до зльоту:

```bash
~/fpv_labs/src/fpv_course/scripts/spawn_obstacle.sh static_box 0.9 1.9
```

Динамічна - під час польоту:

```bash
~/fpv_labs/src/fpv_course/scripts/spawn_obstacle.sh dyn_box -6.3 4.0
```

## Зупинка

Ctrl+C у терміналі місії, потім:

```bash
~/fpv_labs/src/fpv_course/scripts/stop_all.sh
```

## Тести

```bash
source /opt/ros/humble/setup.bash
cd ~/fpv_labs/src/fpv_course
python3 -m pytest test/
```
