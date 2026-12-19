# 하드웨어 설계 및 도면

| 부품 | 제출 자료 |
|---|---|
| [베이스 프레임](BaseFrame/) | 부품 배치 메모와 기준 설계. 버전별 폴더에 CATIA 부품, DXF·DWG 도면, STL 및 배치 이미지가 있다. [V4 메인 프레임과 LiDAR 노즈](BaseFrame/BaseFrame_Previous_Version/Base_Frame_V4/) |
| [카메라 마운트](Camera_Mount/) | V1–V7의 부품·조립 설계. [V7 하우징](Camera_Mount/CameraMountV7/)에는 0°·5°·10° 하향각 부품과 0°·10°의 벽 두께 2.5 mm 출력 모델이 있다. |
| [쇼크 프리로드 링](ShockPreload/) | Slash 4×4 UltraShock용 4 mm C링의 CATIA 부품과 STL |
| [하드웨어 추가부품 계획](하드웨어%20추가부품%20계획.xlsx) | 추가 부품 계획 스프레드시트 |
| [하드웨어 튜닝계획](하드웨어%20튜닝계획.docx) | 차량 하드웨어 튜닝 계획 문서 |

CATIA에서는 `.CATPart`로 개별 부품을, `.CATProduct`로 조립체를 연다. 조립체를 내려받을 때는 참조 부품을 찾을 수 있도록 같은 버전 폴더를 함께 받는다. 2D 도면은 DXF·DWG, 3D 출력 형상은 STL 파일에서 확인할 수 있다.
