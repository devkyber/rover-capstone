# Jumper Attitude 5.3 · 유선 GUI 원본

Jetson으로 이관하기 직전 사용한 Mac GUI와 해당 시점의 ESP32-S3 스케치다. Swift, Arduino 소스와 테스트를 원본 그대로 수록했다.

- [GUI](GUI/Mac/Panel.swift)와 [입력 처리](GUI/Mac/Controller.swift)에서 화면과 조작 조건을 확인할 수 있다. [통신](GUI/Mac/SerialLink.swift)과 [프레임 해석](GUI/Mac/Protocol.swift)은 USB용이다.
- [자세 계산](GUI/Mac/Attitude.swift), [궤적 계산](GUI/Mac/Flight.swift), [3D 표시](GUI/Mac/FlightDrawing.swift), [에너지 표](GUI/energy.csv)를 함께 제공한다.
- [펌웨어](Jumper/V22_Manual_Link/V22_Manual_Link.ino)는 같은 폴더의 모든 헤더를 사용한다. 구형 Wi-Fi 규격 V22M1도 들어 있다. 현재 Jetson 연결에는 V22X1을 사용하는 V22_Executor를 유지한다. 모함 GUI 복구를 위해 이 스케치를 올릴 필요는 없다.
- GUI는 28필드 USB 프레임에서 누적 장전량과 점프 이벤트를 읽는다. 22필드 구형 프레임에서는 일부 기능이 제한된다. GUI/usb-sample.log는 오프라인 시험용이다.

## 빌드 및 오프라인 시험

압축 해제한 이 폴더에서 실행한다. macOS 13 이상, Xcode Command Line Tools, Arduino CLI와 Arduino-ESP32 3.3.12를 사용했다. 아래 명령은 업로드하거나 장치를 조작하지 않는다.

```sh
zsh GUI/build.zsh "$PWD/build-mac"
sh tests/wired.sh
arduino-cli compile --fqbn 'esp32:esp32:esp32s3:FlashSize=4M,FlashMode=dio,PSRAM=enabled,USBMode=hwcdc,CDCOnBoot=cdc,PartitionScheme=default,DebugLevel=none' Jumper/V22_Manual_Link
```

앱은 `build-mac/Jumper Attitude.app`에 생성된다. Jetson Station 웹 화면에 Swift 앱을 직접 설치할 필요는 없다. 무선 인증 키와 비밀번호는 이 묶음에 포함하지 않았다.
