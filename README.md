# クォータニオンを用いたINS/GNSSアルゴリズム

**Quaternion-based INS/GNSS navigation in MATLAB and Simulink**

位置と姿勢をそれぞれクォータニオンで表し、慣性航法の推定値を GPS の位置・速度観測で補正する数値シミュレーションです。水平円旋回を対象に、基準軌道、INS 単独、INS/GNSS 複合航法の結果を比較できます。

The Japanese and English editions are independent Simulink models. Each generates a reference trajectory, IMU readings and GPS fixes. A loosely coupled error-state extended Kalman filter estimates the navigation errors. The model uses separate quaternions for position and attitude.

## モデルと資料 / Models and documentation

| 内容 / Contents | 日本語 | English |
| --- | --- | --- |
| モデル一式 / Model directory | [ThesisLab](ThesisLab/) | [ThesisLab_EN](ThesisLab_EN/) |
| 使い方 / User guide | [PDF](docs/ja/ThesisLab_User_Guide_JA.pdf) · [Word](docs/ja/ThesisLab_User_Guide_JA.docx) | [PDF](docs/en/ThesisLab_User_Guide_EN.pdf) · [Word](docs/en/ThesisLab_User_Guide_EN.docx) |
| 理論とシミュレーション / Theory and simulation | [PDF](docs/ja/ThesisLab_Public_Literature_JA.pdf) · [Word](docs/ja/ThesisLab_Public_Literature_JA.docx) | [PDF](docs/en/ThesisLab_Public_Literature_EN.pdf) · [Word](docs/en/ThesisLab_Public_Literature_EN.docx) |
| ブロックと数式 / Blocks and equations | [PDF](docs/ja/ThesisLab_Block_Equations_JA.pdf) · [Word](docs/ja/ThesisLab_Block_Equations_JA.docx) | [PDF](docs/en/ThesisLab_Block_Equations_EN.pdf) · [Word](docs/en/ThesisLab_Block_Equations_EN.docx) |
| ブロック索引 / Block explorer | [HTML](docs/ja/ThesisLab_Block_Explorer_JA.html) | [HTML](docs/en/ThesisLab_Block_Explorer_EN.html) |
| 比較実験の集計 / Reference statistics | [CSV](ThesisLab/results/comparison/summary.csv) | [CSV](ThesisLab_EN/results/comparison/summary.csv) |

## 実行方法

1. GitHub の **Code → Download ZIP** で全体を取得して展開するか、リポジトリをクローンします。動作確認環境は MATLAB / Simulink R2026a です。
2. MATLAB の「現在のフォルダー」を `ThesisLab` に設定します。`+thesis` と `blocks` を含むフォルダー構成を保ってください。
3. [INS_GNSS_ThesisLab.slx](ThesisLab/INS_GNSS_ThesisLab.slx) を開き、通常モードで **実行** を押します。入力生成、航法計算、作図が順に実行されます。事前のスクリプト実行や実センサは不要です。
4. 結果は `thesisResult.metrics`、モデル内の **Result scopes** と **Filter diagnostics** で確認できます。ブロック索引は展開した HTML をブラウザで開いてください。

**Experiment settings** で旋回半径、速度、飛行時間、ロール・ピッチ、IMU 雑音、GPS の精度・欠測区間を変更できます。ジャイロの減衰率 β と駆動雑音係数 √N はセンサと推定器で個別に指定できます。

## Running the English model

1. Clone the repository or use **Code → Download ZIP** and extract the complete archive. The models were tested with MATLAB and Simulink R2026a.
2. Set the MATLAB Current Folder to `ThesisLab_EN`. Keep `+thesisen` and `blocks` alongside the model.
3. Open [INS_GNSS_ThesisLab_EN.slx](ThesisLab_EN/INS_GNSS_ThesisLab_EN.slx) and click **Run** in Normal mode. The model generates inputs, simulates navigation and plots the results automatically.
4. Inspect `thesisResultEN.metrics`, **Result scopes** and **Filter diagnostics**. Open the downloaded HTML block explorer in a local browser.

Use **Experiment settings** to vary the turn radius, speed, duration, roll, pitch, IMU noise and GPS uncertainty or outages. The sensor and estimator have independent settings for gyro bias decay β and driving noise amplitude √N.

## 標準条件と検算 / Default case

| 項目 / Parameter | 設定 / Value |
| --- | --- |
| 旋回半径・周期 / Turn radius and period | 100 m, 120 s |
| シミュレーション時間 / Duration | 600 s |
| IMU / GPS | 100 Hz / 1 Hz |
| ジャイロバイアス推定 / Gyro bias estimation | On |
| β, √N (sensor and estimator) | 0.016 s⁻¹, 0.00008 (rad/s)/√s |
| 乱数シード / Random seed | 2007 |

標準条件では初期化を含む 601 回の GPS 観測のうち、600 回を補正に使います。観測時刻での複合航法の水平位置 RMSE は約 5.26 m です。これは模擬データによる検算値です。

The initial fix initializes the state. The next 600 fixes update the filter. The expected horizontal position RMSE at all 601 GPS epochs is approximately 5.26 m for this synthetic data set.

## 文献 / References

成岡優『低精度MEMSセンサと汎用GPS受信機の融合による高精度航法システムの研究』（2007年）を参考に作成したシミュレーションです。原文は同梱していません。モデル内の式番号と公開文献の対応は理論解説の第9節、文献一覧は第10節に掲載しています。

The original master's thesis is not included or required to run the models. Sections 9 and 10 of the theory guide relate the equations to published work and distinguish the model's numerical choices from the published algorithms.

- [成岡・土屋（2006）MEMSセンサを用いた低コストINS/GPS複合航法システム](https://fenrir.naruoka.org/download/autopilot/TeX/2006_nenkai/2006_nenkai.pdf)
- [Naruoka and Tsuchiya (2008), High-Performance Navigation System with Integration of Low-Precision MEMS INS and General-Purpose GPS](https://doi.org/10.2322/tjsass.50.284)

