# RobotArm 라이브러리 함수 설명서

이 문서는 ESP32에서 로봇 팔을 제어하기 위한 `RobotArm` 라이브러리의 함수들을 설명합니다. 이 라이브러리는 스크래치(Scratch)와 같은 블록 코딩 환경에서 로봇 팔을 쉽게 사용할 수 있도록 함수들을 제공합니다.

## 기본 사용법

Arduino 스케치(`RobotArm.ino`)에서 라이브러리를 사용하려면, 먼저 `RobotArm.h`를 포함하고 `RobotArm` 객체를 생성해야 합니다.

```cpp
#include "RobotArm.h"

// RobotArm 객체 생성
RobotArm arm;

void setup() {
  // 로봇 팔 초기화
  arm.begin();
}

void loop() {
  // 조이스틱으로 로봇 팔을 자동 제어하려면 이 함수를 호출합니다.
  arm.update();
}
```

---

## 함수 목록

### 초기화

#### `RobotArm(uint8_t i2cAddress = 0x40)`

`RobotArm` 객체를 생성합니다. PCA9685 모듈의 I2C 주소를 인자로 받을 수 있으며, 기본값은 `0x40`입니다.

```cpp
// 기본 주소(0x40)로 객체 생성
RobotArm arm;

// 특정 주소(0x41)로 객체 생성
// RobotArm arm(0x41);
```

#### `void begin()`

로봇 팔 작동에 필요한 모든 하드웨어(시리얼 통신, I2C, 조이스틱 핀, 서보 모터)를 초기화하고, 서보 모터를 기본 위치로 이동시킵니다. `setup()` 함수 안에서 한 번만 호출해야 합니다.

```cpp
void setup() {
  arm.begin();
}
```

### 자동 제어

#### `void update()`

조이스틱의 현재 값을 읽어와 그에 맞춰 로봇 팔의 모든 서보 모터를 자동으로 제어합니다. `loop()` 함수 안에서 계속 호출하면 조이스틱으로 로봇 팔을 실시간으로 조종할 수 있습니다.

```cpp
void loop() {
  arm.update();
}
```

---

## 스크래치 블록용 고수준 제어 함수

아래 함수들은 특정 서보 모터를 직접 제어할 때 사용되며, 스크래치 블록을 만드는 데 유용합니다.

### 각도 설정 함수 (절대 위치)

#### `void setRightArmAngle(int angle)`

오른쪽 팔(서보 1, 채널 4)의 각도를 `0`~`180`도 사이의 값으로 직접 설정합니다.

```cpp
// 오른쪽 팔을 90도로 설정
arm.setRightArmAngle(90);
```

#### `void setBaseRotateAngle(int angle)`

로봇의 몸체(베이스, 서보 2, 채널 5)의 회전 각도를 `30`~`150`도 사이의 값으로 직접 설정합니다.

```cpp
// 베이스를 정면(90도)으로 설정
arm.setBaseRotateAngle(90);
```

#### `void setClawAngle(int angle)`

집게(서보 3, 채널 6)의 각도를 `60`(꽉 닫힘) ~ `180`(활짝 열림)도 사이의 값으로 직접 설정합니다.

```cpp
// 집게를 반쯤 열기
arm.setClawAngle(120);
```

#### `void setLeftArmAngle(int angle)`

왼쪽 팔(서보 4, 채널 7)의 각도를 `35`~`160`도 사이의 값으로 직접 설정합니다.

```cpp
// 왼쪽 팔을 90도로 설정
arm.setLeftArmAngle(90);
```

### 집게 제어 함수

#### `void openClaw()`

집게를 최대로 엽니다 (`180`도).

```cpp
arm.openClaw();
```

#### `void closeClaw()`

집게를 닫습니다 (`60`도).

```cpp
arm.closeClaw();
```

### 이동 함수 (상대 위치)

이 함수들은 현재 위치에서 1도씩 미세하게 움직이는 데 사용됩니다.

#### `void moveRightArm(int direction)`

오른쪽 팔을 `direction` 방향으로 1도 움직입니다. `1`은 각도 증가, `-1`은 각도 감소를 의미합니다.

```cpp
// 오른쪽 팔 각도 1도 증가
arm.moveRightArm(1);

// 오른쪽 팔 각도 1도 감소
arm.moveRightArm(-1);
```

#### `void moveBase(int direction)`

베이스를 `direction` 방향으로 1도 움직입니다. `1`은 각도 증가, `-1`은 각도 감소를 의미합니다.

```cpp
// 베이스를 오른쪽으로 1도 회전
arm.moveBase(1);
```

#### `void moveLeftArm(int direction)`

왼쪽 팔을 `direction` 방향으로 1도 움직입니다. `1`은 각도 증가, `-1`은 각도 감소를 의미합니다.

```cpp
// 왼쪽 팔 각도 1도 감소
arm.moveLeftArm(-1);
```
