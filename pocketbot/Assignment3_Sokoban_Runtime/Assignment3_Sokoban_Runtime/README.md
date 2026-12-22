# Assignment 3 · Pocket Bot 即時辨識與推杯解題

固定相機會持續辨識場地上的杯子與 Pocket Bot。盤面穩定後，Python 會算出每台車的移動和推杯步驟。把計畫載入各車後，Pocket Bot 用黑線循跡，並依序執行。多車以板上的紅外線交接行動權。相機持續觀察，並在杯子抵達目標節點時留下辨識結果。

| 檔案 | 用途 |
| --- | --- |
| live.py | 相機取像、座標校正、杯子與標記辨識、呼叫解題器、確認目標 |
| photo_solver.py | 選照片、點四角、辨識並自動排列目標，確認後輸出解題計畫 |
| recognition.py | 多種 ArUco 字典辨識、未解碼方形標記候選物件 |
| cup_detection.py | 不限瓶蓋顏色的圓形與橢圓輪廓候選、循跡線排除與尺寸檢查 |
| sokoban.py | 解題、步驟重播驗證、輸出小車指令 |
| firmware/main.c | Pocket Bot 的黑線循跡、推杯、轉向、IR 交接與停止 |
| firmware_hex/ | 已編譯的通用韌體、單杯範例與影片盤面分車韌體 |
| build_firmware.py | 用原廠驅動編譯 ATmega328P 的 HEX |
| load_pocketbot.py | 執行前經 UART 把計畫載入各車 |
| examples/ | 影片起始盤面、解題結果、辨識測試影像及現場設定範例 |
| Report.md | 英文技術報告，含驗證範圍與尚待確認的實機項目 |

## 明天整合時先跑的兩個指令

在解壓後的 Assignment3_Sokoban_Runtime 資料夾開 PowerShell。

    python sokoban.py examples/video_board.json --out run/plan.json
    python load_pocketbot.py --plan run/plan.json --robot 1 --inspect

第一個指令會解出影片開頭的六個杯子，清楚列出每步的起點、終點、車號，以及杯子被推到哪裡。第二個指令會驗證計畫並印出車端收到的格式。兩個指令都可在沒接機器人的情況下執行。

若組員已經有 Python 辨識程式，可以在同一層直接呼叫解題器。

    from sokoban import solve, write_json

    scene = {
        "coordinate_system": "bottom-left-y-up",
        "cols": 5,
        "rows": 4,
        "cups": [[2, 2]],
        "goals": [[2, 3]],
        "robots": [{"id": 1, "pos": [1, 0], "heading": "E"}]
    }
    plan = solve(scene)
    write_json("run/plan.json", plan)

座標用兩條黑線相交的**節點**，從照片左下角 [0, 0] 開始，x 向右、y 向上。北 (N) 是 y+1，南 (S) 是 y-1。四角點選順序仍為左上、右上、右下、左下，不受座標原點改動影響。朝向為 N、E、S、W。cols、rows 是節點數。例如五條縱線加四條橫線是 5 × 4 個節點。goals 可明列。省略時依老師最新規則，從**照片最下方那一列的左端向右**逐格排列；該列為 y=0，填滿後往 y=1、y=2 依序從左向右繼續排列。目標數等於杯子數，並跳過 walls 中的禁入節點。舊影片與已配套燒錄的範例保留原本的實際盤面與明列目標，但座標已轉成新制；一般照片及即時模式不用選舊範例設定檔。

新版 scene.json、plan.json、Petoi 搬運輸出及範例都使用 `coordinate_system: "bottom-left-y-up"`。plan.json 的格式版本為 `pocketbot-sokoban-plan-v2`。舊版 v1 計畫不允許直接重新編譯或由新版工具上傳，請重新辨識、確認解題並 Export HEX；不要誤用舊回合的 HEX。
自行建立的 JSON 盤面或含 goals/walls 的相機設定，必須標記 coordinate_system。若仍是舊左上原點的盤面，加入 `"coordinate_system": "top-left-y-down"` 後載入會自動換算，y_new = rows - 1 - y_old；新盤面請用 `"bottom-left-y-up"`。直接呼叫 Python solve(scene) 時預設新制。corners_px 仍為 OpenCV 像素座標，不需翻轉。相同實際路徑的車端指令、run ID 和既有範例 HEX 不受座標換算影響；不需重裝工具或更改 Fuse。

每筆 steps 含 robot_id、kind、from、to、heading、command。推杯還會有 cup_from、cup_to。例如車子從 [2, 0] 向北走進 [2, 1]，將該處杯子推至 [2, 2]，kind 為 push。command 以車身朝向為基準，F 直走、L 左轉後走、R 右轉後走、U 掉頭後走一個節點。小寫 f、l、r、u 是推杯。

整合時兩邊先對齊**左下原點、目標節點、車號與標記貼紙朝向**。若組員提供 cups 和 robots，可保留其辨識程式。若組員已能接收車端命令，可在確認相對轉向與推杯語意後，讓其控制器消費 steps。這份的車端程式則使用 load_pocketbot.py。

## Choose the recognition source

Double-click `Start_Photo_Solver.cmd` or run `python photo_solver.py` in the mstpp environment. Choose **Image / Photo** or **Real-time Camera** (camera index 0 by default, optional JSON configuration for either source). Both use the same review and editing interface. The live camera freezes after three matching recognition samples; alternatively click **Freeze Frame & Review**. No plan is generated until the user confirms. Use `python photo_solver.py --photo` to skip the source picker.

## Detection review and solve

1. Set the number of junction columns and rows, **Cup Detection** mode and marker family (use **Auto** if the marker family is unknown). If Petoi has a marker, enter its separate tag ID; otherwise mark it manually if it is on the field. Mark the four outer junctions clockwise from top left.
2. The software detects Pocket Bots with readable unique tags, plus cup positions. **Cup Detection** has three modes:
   - **Auto** (default): circular/elliptical shape, grayscale edges and saturation evidence; no fixed hue. It attempts to detect different colors in the same frame.
   - **Shape Only**: grayscale shape and edge evidence, useful if color is not informative.
   - **Specific Color**: legacy hue-based detection; choose a Cup Color. Use the same Cup Detection mode for live goal monitoring. After changing the mode click **Detect Again** and review.
   
   A detected cap between junctions is shown as **Cup: off-grid** and counted in the target total, but solving is blocked. Physically place it on a junction and click Detect Again (or capture a fresh frame); use Move Object or Delete Object only to correct mistaken detections. The detector is heuristic; glare, heavy shadows, highly oblique views and low-contrast black/white caps may require correction. The optional JSON keys `cap_min_diameter`, `cap_max_diameter` (default 0.22 and 0.65 grid pitches) and `cap_edge_contrast` (default 16) tune the shape detector. `cap_detection` accepts `auto`, `shape`, or `color`. Existing headless JSON configs that specify cap_colors without cap_detection keep legacy color mode; the interactive UI defaults to Auto unless the config specifies cap_detection.  The summary lists each robot ID, position and heading. Auto scans the installed predefined ArUco/AprilTag families and tries contrast enhancement and upscaling. If a square marker cannot be decoded or has conflicting readings, it is marked **Robot? ID / heading ?**. This is only a candidate, not a confirmed robot. Select/Edit it, enter the correct ID and choose the heading, then click the same junction to apply; mark it Petoi or delete it if appropriate. Planning is blocked until every candidate is resolved. Verify readable IDs and heading against the physical robots too. A missing or incorrect detection can also be edited. Robot count is not fixed in the UI; the existing solver/firmware supports 1–8 robots and 1–10 cups.
3. Use **Add / Update Robot**, **Select / Edit Robot**, **Add Cup**, **Move Object**, **Delete Object**, **Mark Petoi**, or **Detect Again**. Targets appear automatically, bottom-left to right, then the next row above, one per cup. In auto mode, adding or deleting cups updates targets. **Toggle Goal** enables manual targets; **Auto Targets** restores the automatic rule. A JSON configuration with explicit goals starts in manual mode; cup tag IDs are optional. Targets are frozen while confirming Petoi relocations. Click **Confirm & Solve** and verify the summary.
4. If a Pocket Bot solution exists, park Petoi outside the workspace and confirm export. The solver writes scene.json, observation.png and plan.json into a unique run directory. Export locks the task against further Petoi assistance; the live camera may continue monitoring goal occupancy. Do not select **Start New Task** until all vehicles have stopped and a new task is intended.

### Petoi assistance (before Pocket Bot starts)

If the Pocket Bot-only solver proves the initial board unsolvable, search for a sequence of cup pick-and-place operations into empty junctions. Pocket Bot poses stay fixed. The planner prioritizes zero direct placements on targets; only when lower-target-count layouts are proven insufficient may it increase the number of direct target placements. Then it prefers fewer Petoi moves, fewer Pocket Bot pushes and steps among the plans found, and shorter grid relocation distance. The Pocket Bot follow-up must contain at least one push and pass replay validation. The underlying weighted search is not guaranteed to return globally shortest Pocket Bot plans. Search limits are reported as inconclusive, not as proof that a target move is necessary.

The output `petoi_relocation.json` contains the ordered moves, resulting board, direct-target placement count and verified Pocket Bot preview; `petoi_observation.png` annotates the suggested moves. This is a grid-level proposal, not Petoi motor control or collision-free continuous-space motion planning. Apply ALL relocations, park Petoi outside the workspace, then capture a new photo or refresh the camera (editing the old frame alone cannot release the plan). Confirm the actual scene matches the planned board before exporting the Pocket Bot plan. No further Petoi assistance is allowed in that task once the Pocket Bot phase is exported. The phase lock is in the running application, not a physical robot interlock.

## 相機辨識

    python -m pip install -r requirements.txt
    python live.py --config examples/camera_fixture_config.json --still examples/camera_fixture.png --out test_run
    python live.py --config examples/live_config.json --source 0

第二行為無視窗測試模式，使用已標定的斜視測試圖；第三行會開啟與圖片相同的確認介面。現場設定請依實際場地調整。相機固定後標記左上、右上、右下、左下四個交點；移動相機後需重新標定。車上標記的上緣應對準車頭；已旋轉安裝可在設定檔填 marker_heading_offsets。Petoi 使用獨立標記，且開始 Pocket Bot 階段前須由操作者確認停在場外。

## AVRISP mkII：介面直接輸出與燒錄（Windows）

將 `PocketBot_ISP_Update.zip` 與 `PocketBot_Windows_Tools.zip` 內的內容直接解壓縮到既有的
`Assignment3_Sokoban_Runtime` 根目錄（`photo_solver.py` 所在層）。工具包的
`tools/avr8-gnu-toolchain-win32_x86_64/bin`、`tools/avrdude`、`tools/pocket-bot-downloads-main` 會自動被找到，不需修改 PATH。
`tools/installers` 放有 Zadig 及 Microchip Studio web installer。Microchip Studio 是 optional；獨立 AVR-GCC 已可完成編譯。
Windows 首次使用原廠 AVRISP mkII 相容燒錄器，請依原廠 [AVRISP mkII 設定](https://www.midnightmake.com/pages/mmp-setup) 確認 USB 驅動。
若使用 AVRDUDE 且需要 WinUSB，連接燒錄器、開啟 Zadig，Options → List All Devices，**只選定 AVRISP mkII**，確定老師允許再安裝 WinUSB。切勿變更其他設備驅動。
若老師已建立可用的燒錄環境，不要任意更換驅動。

1. 啟動 `python photo_solver.py`，辨識、校正、解題。若需要 Petoi，必須完成所有搬杯、停在場外、重新辨識並確認後才能取得最終計畫。
2. **Export HEX**：確認計畫編號以及所有 robot ID 後，只編譯不燒錄。輸出在此回合的
   `run/photo_.../hex_nav5_boundary_A/PocketBot_<ID>.hex`，附 `hex_manifest.json`。每台韌體含同一完整計畫但各自的 slot。
   已所有瓶蓋到達目標且沒有移動時，不須生成/上傳韌體。舊 hex 資料夾會保留，不會被新版 Export HEX 使用。
3. **Upload to Pocket Bot**：確認實際機器人的標籤 ID。每次只接一台。必須取得老師同意，
   依 [原廠接線及供電說明](https://www.midnightmake.com/pages/using-the-mmp) 正確接入六針 ISP 燒錄線，電池供電並開機；固定車身、抬起輪子，避免程式重啟造成意外移動。
   AVRDUDE 先讀晶片簽章 1E950F (ATmega328P) 及原廠 low fuse 0xCE（確認 stock clock 設定），也讀取 high fuse 確認 EESAVE 已啟用；不同則停止，**不寫 Fuse 或 Lock bits**。
4. **再次確認**正確的物理標籤 ID 及覆寫韌體。先將原始 Flash、EEPROM 備份到 `run/photo_.../backups/`，若備份失敗不寫入。
   再燒錄並驗證 Flash；燒錄過程不拔線或斷電。只有 EESAVE 已啟用才允許自動燒錄，以保留 Teach Run；備份保留於資料夾內。
   晶片型號簽章不能辨識機器人個別 ID，必須人工確認。
5. 每台燒錄完成、計畫編號一致且放回原起點/朝向後，依下方校正及多車啟動步驟進行，先讓其他執行車等待，再啟動計畫第一步那台車。
   既有程式不會在燒錄成功時自動開始移動；上電後會讀取有效的 Teach Run，無效才要求重新校正；仍須按車端按鈕。
   
也可用命令列（請取代實際路徑）：

    python pocketbot_isp.py export --plan run/plan.json
    python pocketbot_isp.py probe
    python pocketbot_isp.py flash --plan run/plan.json --robot 1

`flash` 會要求輸入 `FLASH 1` 確認才寫入。同一回合已生成且與目前韌體原始碼相符的完整 HEX 可直接重複使用；如果原計畫、韌體原始碼或 HEX 被改動，
程式拒絕燒錄。重新解題會產生新的回合目錄。不要直接執行原廠 `program-win.bat`，因為該指令會寫 Fuse 且燒錄原廠範例韌體，而非目前解題。
使用者已選定 A 版控制策略；本次正式整合仍須在真車上確認，尤其多車 IR 交接。


## Navigation v5-boundary-A：Teach Run + 邊界感知 + 動態停車

本正式版採用實測比較的 A 版控制設定，EEPROM Teach 格式不變。每次 Export HEX 依已驗證的 plan.json、場地尺寸及各車朝向計算每一步的邊界旗標；每台車的完整路線和旗標一起嵌入 Flash，且與該車的計畫資料逐位元組綁定，避免 UART 換成不相符的路線。

| 控制項目 | 一般路段 | 朝場外抵達交叉點 |
|---|---|---|
| PD 基準速度 | 23 | 接近時 16 |
| 交點偵測時間窗（依學到的 arrival_ms，邊界慢速時間以 PWM 比例估算） | 0.75T～1.50T | 0.75T～1.30T |
| 交點黑度 | 原門檻，連續兩筆 | 原門檻約 90%，不低於直線黑度加 5（不超原門檻），至少兩顆感測器見黑，連續兩筆 |
| 逾時重試 | 額外最多 200 ms，持續讀取 Sensor | 無 |
| 停車補償 | 速度 18，動態 240～300 ms（未觀察到下降時 270 ms） | 同一般路段 |

停車補償以離開交叉黑帶的兩筆黑度下降讀值作為參考，時間加 120 ms 後限制在 240～300 ms；實際停車受感測週期影響。一般左右轉 1000 ms；U/u 迴轉：前進 200 ms → 停 150 ms → 右轉 1000 ms → 停 150 ms → 前進 200 ms → 停 150 ms → 右轉 1000 ms。兩次預前進各依計畫的名義方向判斷，朝場外時取消前進但保留停頓。推杯以一格學習時間的 50% 前進、停頓、50% 倒退。無解或遺失黑線時停車，不把逾時當成抵達。角度及慢速距離換算為實測／估計，無絕對姿態回授；邊界辨識依規劃而非真實位置，不保證不出界。求解器以原地轉向建模，額外前進仍可能碰杯、碰其他車或造成偏移。整合版多車實機驗收仍需要完成。

### 先教學、再測試

1. 每台車使用相同場地、紙張、電量與行駛速度校準。已有有效且適用當前場地的 Teach 資料就不必重新教學。
2. 可燒錄本次更新新增的 `firmware_hex/motion_test/TEACH_AND_SQUARE_NAV5.hex`。Microchip Studio → Device Programming → AVRISP mkII → ATmega328P → ISP → Apply → Memories → Flash → 選擇 HEX → Program → Verify。
3. **確認 high fuse 的 EESAVE 已啟用（bit 3 = 0，例如先前讀到的 D1）**。在 Fuses 頁只讀取，不修改。若未啟用，手動 ISP 擦除可能清除 EEPROM；由老師確認設定，或燒錄正式 HEX 後重新 Teach。不可把舊 EEPROM 備份直接寫到不同車。
4. 沒有有效資料時白燈：將三個感測器都放白底，按一下。橘燈：將三個感測器都放在黑色參考區，按一下。藍燈：無瓶蓋、無其他車，放在交點、車頭朝直線且前方至少三個交點，按一下開始循線。三次通過交點時各短按一下（感測器到交點時）；第三次後停車並寫入 EEPROM。
5. 淡藍／青色待命時放回起點。短按啟動正方形測試；長按至少 1.5 秒後放開則重新 Teach。正式版青色待命也可以長按重新 Teach，但教學完成後務必回到計畫開始時確認的節點及方向，再短按。執行中按按鈕停止；教學行走中長按停止。測試不要靠桌邊。
6. 可另外燒錄此次更新的 `firmware_hex/motion_test/TEST_FINAL_UTURN.hex`（使用新版 build_firmware.py 的 --test U 生成），放在空場內部交點，藍燈待命時短按，單獨執行正式迴轉（不接後續直行）。完成後青燈，重新上電才能再測。確認內部與場地邊緣交點都能停準；如果兩種交點黑度差異過大，同一門檻未必能同時辨識。換場地時先驗證舊資料是否適用，必要時重新教學。失敗時不要繼續執行計畫。

### 正式解題與燒錄

1. 重新開啟 Python 介面、開始新任務、辨識照片或相機畫面。檢查所有車號、姿態、杯子、目標與 Petoi（若有必要，先完成 Petoi 搬運並停到場外，然後重新辨識）。
2. Confirm & Solve → Export HEX → 確認編號。Open Output Folder，進入目前回合的 `hex_nav5_boundary_A`。不要再燒錄舊 `hex`、`hex_nav2`、`hex_nav3`、`hex_nav4`、`hex_nav5`、`hex_nav6`、`hex_nav7`、`hex_nav5_1800`、`hex_nav5_1900`、`hex_nav5_final` 裡的舊檔，也不要使用舊範例 HEX。
3. 各台車一對一燒錄 `PocketBot_<ID>.hex`，依前一節確認 EEPROM 保留及 Flash Verify。不得將同一台車的 HEX 誤燒到不同 ID。
4. 所有車上電，確認已有適用的 Teach 資料、放回原起點及朝向。青色待命。多車先短按其他執行車（等 IR，紫燈），再啟動計畫第一步的車。單車直接短按。車子本身的 IR 硬體負責交接，不需額外外接 IR bridge；須在實際場地測試通訊方向、距離與可靠性。
5. 車端停止後用相機核對實際杯子是否到達目標。若紅燈或動作與規劃不符，停止所有車，重新辨識／確認盤面後才生成新的計畫。不要在未恢復盤面的情況下重新執行舊 HEX。

### 錯誤碼（紅燈每組閃爍次數）

| 次數 | 原因 |
|---|---|
| 1 | 手動或遠端停止 |
| 2 | 黑線遺失 |
| 3 | 超出時間窗，未辨識到交點 |
| 4 | 轉向逾時 |
| 5 | IR 交接逾時 |
| 6 | 計畫資料驗證失敗 |
| 7 | Teach 模型無效或學習失敗 |

校正期間紅燈恆亮代表黑白差異不足，按一下重做。原廠低電壓保護的多顆 LED 快閃與上述錯誤碼不同。

### 手動編譯（選用）

使用現有 AVR-GCC 與原廠驅動：

    python build_firmware.py tools/pocket-bot-downloads-main --toolchain tools/avr8-gnu-toolchain-win32_x86_64/bin --test T --out firmware_hex/motion_test/TEACH_AND_SQUARE_NAV5.hex
    python build_firmware.py tools/pocket-bot-downloads-main --toolchain tools/avr8-gnu-toolchain-win32_x86_64/bin --test P --out firmware_hex/motion_test/TEST_PUSH_TURN_50_NAV5.hex

T 是教學／正方形測試，P 是推杯、退回、右轉、直走一格測試。若需校準推距，可分別以 `--define PUSH_FORWARD_PERCENT=50 --define PUSH_REVERSE_PERCENT=50` 調整並測試。正式版 Export HEX 使用原始碼的預設 50%。T/P/F 為原有獨立校準與動作測試，非完整正式路線，保留原有直行/Teach 診斷方式。正式運行應使用 Export HEX，因為舊 UART 協定只傳動作序列、未包含場地幾何。通用 UART 韌體不具邊界感知，不建議用於正式場地；載入不同路線必須重新 Export HEX。

### 驗證範圍

原有辨識、左下原點、自動目標排列、求解器、Petoi 前置階段、計畫格式與 IR 交接協定保留。A 版正式控制通過 24 步模擬及 3×3、5×4、6×5（含雙車、三車）的 AVR HEX 編譯和內嵌資訊檢查；本機缺少 OpenCV，未重跑需 OpenCV 的 GUI 測試。正式整合未做實機驗收，尤其多車與邊界須實測。測試程式只模擬感測器、時間、EEPROM 與 IR 封包，不代表真車一定能成功。

## Automated regression tests

Run `python -m unittest discover -s tests -v` from this folder. The tests cover mixed-color caps, off-grid caps, line rejection, bottom-row targets, automatic updates, unresolved tag review, multi-robot recognition, detection review/editing, target-avoidance and necessary target moves, multiple Petoi relocations, search limits, and phase locking. GUI tests require a desktop display. The supplied camera fixture is a static image, not a real hardware test.
