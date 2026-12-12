# BeamCars (Fabric 1.21.11)

BeamNG風の **ノード&ビーム ソフトボディ物理** で動く車Mod。セダン / 2tトラック / GT。

## ビルド
必要: **JDK 21**、インターネット接続(初回のみ依存取得)
```
./gradlew build          # Windows: gradlew.bat build
```
`build/libs/beamcars-1.0.0.jar` を `mods/` へ (Fabric Loader 0.18+ と Fabric API 0.141.7+1.21.11 も必要)。
開発起動: `./gradlew runClient`

## 遊び方
- クリエイティブの「道具」タブ(または `/beamcars spawn sedan|truck|gt`)から車を設置
- 右クリックで乗車 / Shift+右クリックで回収 / 鉄インゴットを持って右クリックで修理(復元)
- **W**=アクセル **S**=ブレーキ・後退(ATが自動でR/D切替) **A/D**=ステア **Space**=サイドブレーキ **Shift**=降車
- `/beamcars repair|remove|info` (最寄りの車)
- 設定: `config/beamcars.properties` (substeps=物理ステップ数, meshQuality=1〜3, crashDamage, runOverDamage, sounds)

## 実装内容
- 車体: 約90ノード・約620ビーム(車種別)。各ビームは弾性→塑性変形(永久変形)→破断。クランプルゾーン/乗員セルで剛性を差別化
- サスペンション: Aアーム+ばね/ダンパ+バンプストップ+スタビライザー、タイヤは垂直ばねの球接触
- タイヤ: 複合スリップ(縦横)モデル、陰的積分、路面別グリップ(氷/雪/砂/土)、ABS/TCS
- ドライブトレイン: トルクカーブ、AT(キックダウン付)、LSD、レブリミット、エンジンブレーキ、FF/FR
- 空力抗力・ダウンフォース(GT)、水の浮力・抵抗、轢きダメージ、衝突での搭乗者ダメージ
- 物理は 800Hz(40サブステップ/tick)、サーバ権威。全ノード位置を毎tick配信し、クライアントは補間+カトマル・ロムで滑らかに変形描画(凹みで暗色化)
- エンジン/スキール/衝突音(生成)

## 動作確認について / 既知の制限
- 物理コア(`dev.beamcars.physics`)はMinecraft非依存で、`tools/PhysicsHarness.java` によりヘッドレス検証済み
  (加速・制動0.94G・旋回・54/108km/h壁衝突・静止スリープ・保存/復元)。約1ms/tick/台
- **Minecraft連携部分(エンティティ/描画/通信)は 1.21.11 の Mojang マッピングに合わせて書きましたが、
  この環境ではMinecraft本体をダウンロードできずコンパイル未確認です。** 万一コンパイルエラーが出たら
  エラー行のメソッド名だけ調整してください(描画API周りが最も変更が多い箇所)
- 車同士の衝突、車体の部品脱落、プレイヤーが車の上に乗ることは未対応
- 負荷が高い場合は `substeps` を 24〜30、`meshQuality` を 1 に
