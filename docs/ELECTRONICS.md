[English](#english) | [한국어](#한국어)

<a id="english"></a>

# Electronics and power draft

**HRI update:** add a Raspberry Pi 4, nose camera and USB microphone/speaker audio. Use a separate regulated logic rail and review USB backfeeding. Full wiring, API and packaging plan: [HRI.md](HRI.md).

The motors are XC330-M288-T (4: hip pitch, knees) and XL330-M288-T (10: other leg joints, neck, shoulders); the user confirmed this provisionally on 2026-12-02. Both use half-duplex TTL and an internal driver. Recommended voltage is 5V; allowed range is 3.7–6V. The 2026-11-30 design package uses a 3S 1800mAh pack (12.6V full), so **never connect the battery directly to the motors**.

Candidate path: 3S battery (2S in earlier drafts) → disconnect switch/fuse → 5V motor converter → external distribution harness → left/right motor branches. Review logic power for the controller and IMU, and connect common GND and communication DATA. Do not parallel outputs from different regulators.

OpenRB-150 lists a 3A DYNAMIXEL current limit. Do not route the full motor load through the board or one servo cable. We have not confirmed whether its DYNAMIXEL ports pass VIN straight through: assume they do, and feed the motors from the 5V converter only. Review external power injection, separated power wiring and DATA/GND paths in a schematic. Check backfeeding between USB and external supplies.

At 5V, stall current is 1.80A per XC330-M288-T and 1.47A per XL330-M288-T: 4 × 1.80 + 10 × 1.47 = 21.9A for all 14, without the belly servo. This is a worst case, not an average walking-current estimate. Do not assume a candidate 10A UBEC handles every transient: size it from actual current limiting, peaks, voltage sag and heat. The converter model is still unselected; check its input range covers 3S.

**Gains:** the simulation uses position P 3200 (trained over 2400–4000) with no D or I gain. Factory defaults are P 1100 / D 500 (XC330) and P 400 / D 0 (XL330). Gains are in RAM and must be set at every power-up. Not tested on hardware: start low with a PWM limit and step up.

Record a schematic, connector ratings, power budget, low-voltage monitoring/cutoff, converter settings, purchasing candidates and one-leg load tests. Review communication and power sequencing together.

Manufacturer references: [XC330-M288-T e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xc330-m288/), [XL330-M288-T e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/), [XL330](https://www.robotis.com/shop/item.php?it_id=902-0163-000), [OpenRB-150](https://www.robotis.com/shop/item.php?it_id=902-0183-000). Pricing and candidates are in the [BOM](../hardware/bom/README.md).

---

<a id="한국어"></a>

# 전장과 전원 초안

**HRI 변경:** Raspberry Pi 4, 코 카메라, USB 마이크·스피커를 추가하고 별도 로직 전원과 USB 역급전을 검토합니다. 배선·API·배치 계획은 [HRI.md](HRI.md)를 따릅니다.

모터는 XC330-M288-T 4개(고관절 피치·무릎)와 XL330-M288-T 10개(나머지 다리 관절·목·어깨)이며, 2026-12-02 사용자가 잠정 확인했습니다. 둘 다 TTL 반이중 통신과 내장 드라이버를 사용합니다. 권장 5V, 허용 3.7~6V입니다. 2026-11-30 설계 패키지는 3S 1800mAh 팩(만충 12.6V)을 사용하므로 **배터리를 모터에 직접 연결하지 않습니다**.

후보 연결: 3S 배터리(이전 초안은 2S) → 차단 스위치·퓨즈 → 5V 모터 변환기 → 외부 분배 하네스 → 좌우 모터 분기. 제어기·IMU는 로직 전원을 검토하고 공통 GND 및 통신 DATA를 연결합니다. 서로 다른 레귤레이터의 출력을 병렬로 연결하지 않습니다.

OpenRB-150의 DYNAMIXEL 허용전류는 3A로 표시되어 있습니다. 전체 모터 전류를 보드나 한 개 서보 케이블로 모두 통과시키는 연결은 채택하지 않습니다. DYNAMIXEL 포트가 VIN을 그대로 통과시키는지 확인되지 않았으므로 통과한다고 가정하고, 모터는 5V 변환기에서만 공급합니다. 외부 전원 주입, 전원선 분리, DATA/GND 연결 방식은 회로도로 검토합니다. USB 전원과 외부 전원의 역급전도 확인합니다.

5V 스톨 전류는 XC330-M288-T 1.80A, XL330-M288-T 1.47A이므로 14축 합산은 4 × 1.80 + 10 × 1.47 = 21.9A입니다(배 서보 제외). 최악의 경우이며 보행 평균 전류로 사용하지 않습니다. 10A UBEC 후보가 모든 순간 부하를 감당한다고 가정하지 말고, 실제 전류 제한·피크·전압 강하·발열로 용량을 정합니다. 변환기 모델은 미정이며 입력 범위가 3S를 포함하는지 확인합니다.

**게인:** 시뮬레이션은 위치 P 3200(학습 범위 2400~4000), D·I 없음입니다. 공장 기본값은 XC330 P 1100 / D 500, XL330 P 400 / D 0입니다. RAM 값이므로 전원을 켤 때마다 설정합니다. 실물 미검증이므로 PWM 제한을 걸고 낮은 값부터 올립니다.

필요한 자료: 배선도, 커넥터별 정격, 전원 예산, 저전압 감시/차단, 변환기 설정, 구매 후보, 단일 다리 부하 시험. 통신·전원 시퀀스를 함께 검토합니다.

제조사 근거: [XC330-M288-T e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xc330-m288/), [XL330-M288-T e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/), [XL330](https://www.robotis.com/shop/item.php?it_id=902-0163-000), [OpenRB-150](https://www.robotis.com/shop/item.php?it_id=902-0183-000). 가격·후보는 [BOM](../hardware/bom/README.md)을 따릅니다.
