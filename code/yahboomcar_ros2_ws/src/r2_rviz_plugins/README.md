# r2_rviz_plugins

RViz 2 플러그인. 지금은 보기 방식 하나입니다.

## TouchTopDown (`r2_rviz_plugins/TouchTopDown`)

표준 평면 보기(TopDownOrtho)와 같고, 손가락 끌기만 다릅니다.

| 조작 | TopDownOrtho | TouchTopDown |
|---|---|---|
| 한 손가락(왼쪽 버튼) 끌기 | 회전 | **이동** |
| Ctrl + 끌기 | 회전 | 회전 |
| 휠, 오른쪽 끌기 | 확대·축소 | 확대·축소 |
| 가운데 끌기 | 이동 | 이동 |

로봇 화면은 터치 화면이라 손가락 끌기가 왼쪽 버튼 끌기로 들어옵니다. 표준 보기에서는 지도가 돌아가서 만들었습니다.
`scripts/rviz/nav_saved_map.rviz`의 보기가 이것입니다. 플러그인을 못 읽으면 RViz가 오류를 보여 주므로, 그때는 RViz의 Views 패널에서 TopDownOrtho를 고르면 됩니다.
