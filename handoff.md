# Handoff Document 鈥?Pingpong Ball Robot

## 椤圭洰姒傚喌

鍩轰簬 OpenMV + STM32 + 楹﹀厠绾冲杞殑涔掍箵鐞冩崱鎷惧皬杞︺€?
## 鏈€鏂扮姸鎬侊紙2026-09-20锛?
### 宸插畬鎴?- 鉁?OpenMV IDE v5.0.0 瀹夎浜?D:\OpenMV
- 鉁?GitHub CLI 瀹夎浜?D:\gh-cli\bin
- 鉁?PuTTY 涓插彛璋冭瘯宸ュ叿瀹夎浜?D:\putty.exe
- 鉁?GitHub 绉佹湁浠撳簱鍒涘缓锛歽lk23/pingpong-ball-robot
- 鉁?SSH 瀵嗛挜缁戝畾锛屾帹閫佸厤瀵?- 鉁?STM32 閫昏緫浠ｇ爜鍏ㄩ儴鍐欏畬锛坲art_protocol / robot_control / motor_control / main.c锛?- 鉁?OpenMV 瑙嗚浠ｇ爜浠ラ湇澶彉鎹㈠渾褰㈡娴嬩负鏍稿績

### 妫€娴嬬畻娉曠幇鐘讹紙2026-09-19 鏈€缁堢増鏈級
- 閲囩敤绾舰鐘舵娴嬶紙鐏板害鍥?+ find_circles锛夛紝涓嶄緷璧栭鑹?- 澶氬抚纭鏈哄埗锛氳繛缁?3 甯у湪鐩歌繎浣嶇疆鍑虹幇鍦嗗舰 鈫?纭鏄悆
- 甯х巼绋冲畾 44~46 fps
- 鍊熼壌椤圭洰锛歨ttps://github.com/ethqunzhong/findball-opencv锛圚SV棰滆壊+闇嶅か鍦嗚瀺鍚堟娴嬶紝鏈」鐩畝鍖栦负浜嗙函褰㈢姸锛?
### 寰呭姙
- 鈴?STM32 鍨嬪彿鏈‘瀹氾紝motor_control.c 鐨?HAL 濉厖鏈畬鎴?- 鈴?STM32CubeMX / STM32CubeIDE 鏈畨瑁咃紙闇€鍘?ST 瀹樼綉涓嬭浇锛?- 鈴?纭欢寮曡剼閰嶇疆鏈‘瀹氾紙寰呰喘涔扮‖浠跺悗濉啓 docs/hardware_pin_template.md锛?- 鈴?棰滆壊闃堝€兼湭鏈€缁堟爣瀹氾紙褰撳墠姗欒壊鐞冮槇鍊?ORANGE_TH = (0, 100, 0, 19, 18, 40) 浠呬綔娴嬭瘯鐢級
- 鈴?鐧借壊鐞冩娴嬪皻鏈坊鍔?
## 鎿嶄綔椤荤煡

### 濡備綍杩愯浠ｇ爜
1. IDE 涓細File 鈫?Open 鈫?F:\main.py 鈫?Ctrl+R 杩愯
2. 鐙珛杩愯锛堜笉渚濊禆 IDE锛夛細浠ｇ爜鐑у綍鍦?F 鐩橈紝涓婄數鑷姩杩愯锛岀敤 PuTTY 鏌ョ湅涓插彛杈撳嚭
3. 淇敼 F:/main.py 鍚庯細淇濆瓨 鈫?鎷旀彃 USB锛堟澘瀛愭棤 RST 閿紝闈犳嫈鎻掑浣嶏級

### F 鐩樻枃浠剁嫭绔嬭繍琛屼紭鍏堢骇
- F:\main.py锛堝叆鍙ｏ紝鐙珛杩愯鏃舵澘瀛愪笂鐢佃嚜鍔ㄦ墽琛岋級
- config.py / ball_detector.py 鏆傛湭浣跨敤锛堝叏閮ㄩ€昏緫鍦?main.py 涓級

### 璋冨弬鏂瑰紡
鎵€鏈夊弬鏁伴泦涓湪 F:\main.py 椤堕儴锛屼慨鏀瑰悗淇濆瓨 鈫?鎷旀彃 USB 鍗冲彲鐢熸晥锛屾棤闇€ IDE銆?
## 鍏抽敭 Bug 涓庨檺鍒?
### 鈿狅笍 鑷村懡锛歄penMV v5.0.0 缁樺浘鍑芥暟瀛樺湪 Bug
- draw_circle()銆乨raw_cross()銆乨raw_rectangle() 浼?RGB 鍏冪粍 (255,0,0) 鎴栧崟涓暣鏁伴兘浼氭姤閿欙細TypeError: object 'int' isn't a tuple or list
- 鍗充娇浼?tuple 涔熸姤 'int' 閿欒锛屽嵆浣夸紶 int 涔熸姤 'tuple' 閿欒鈥斺€旂湅浼兼槸 C 灞傚嚱鏁扮鍚嶈В鏋?bug
- 缁撹锛歷5.0.0 鍥轰欢鎵€鏈夌粯鍥惧嚱鏁板潎涓嶅彲浣跨敤锛屾棤娉曞湪鐢婚潰涓婄敾妗?鍦?鍗佸瓧
- 涓嶅奖鍝嶆娴嬪拰涓插彛鍙戦€佸姛鑳?
### 鈿狅笍 缂栫爜闂
- 閫氳繃 PowerShell 鍐欏叆 F:\main.py 鏃讹紝涓枃娉ㄩ噴浼氬鑷?MicroPython 缂栬瘧鎶ラ敊
- 蹇呴』浣跨敤绾?ASCII 浠ｇ爜鍐欏叆锛屼笉鑳芥湁浠讳綍涓枃娉ㄩ噴
- 瑙ｅ喅鏂规锛氬缁堝潥鎸佸叏鑻辨枃娉ㄩ噴 + 閬垮紑涓枃

### 鈿狅笍 F 鐩樺啓鍏ユ崯鍧忛棶棰?- 閫氳繃 Copy-Item 鍐欏叆 .py 鏂囦欢鍙兘甯?BOM 澶达紝瀵艰嚧鏉垮瓙涓?MicroPython 杩愯鏃舵姤璇硶閿欒
- 蹇呴』浣跨敤 [System.IO.File]::WriteAllBytes() + ASCII 缂栫爜鍐欏叆

### 鈿狅笍 IDE vs F 鐩樼殑涓ゅ浠ｇ爜鏈哄埗
- IDE 鐐?鈻?杩愯 = 璺戠殑鏄?IDE 缂栬緫鍣ㄤ腑鐨勪唬鐮?- F 鐩樹唬鐮?= 鏉垮瓙鏂數鍚庝笂鐢佃嚜鍔ㄨ繍琛岀殑浠ｇ爜
- 涓よ€呬笉鍚屾锛佹敼 F 鐩樺悗 IDE 涓嶄細鑷姩鏇存柊
- 姝ｇ‘鎿嶄綔锛欼DE 鈫?File 鈫?Open 鈫?F:\main.py 鈫?Ctrl+R

### 鈿狅笍 鐧借壊鐞冮槇鍊煎啿绐?- WHITE_TH = (60, 100, -10, 10, -10, 10) 澶锛屼細鎶婃暣涓敾闈㈣瘑鍒负鐧借壊
- 褰撳墠浠ｇ爜宸插幓鎺夌櫧鑹查槇鍊硷紝浠呭湪妫€娴嬫鑹叉椂宸ヤ綔
- 寰呭悗缁噸鏂版爣瀹氱櫧鑹查槇鍊煎悗鍔犲叆

### 鈿狅笍 棰滆壊妫€娴?+ 褰㈢姸妫€娴嬪弻杩愯瀵艰嚧鍗￠】
- 鍚屾椂杩愯 find_blobs 鍜?find_circles 甯х巼浼氭毚璺岃嚦 10fps 浠ヤ笅
- 褰撳墠鐨勭函褰㈢姸妫€娴嬶紙find_circles only锛夊抚鐜囩ǔ瀹?44~46 fps

## 鏋舵瀯璁炬兂锛堢敤鎴风‘璁ょ殑鏂规锛?
### 宸￠€荤瓥鐣?```
鐜嚎宸￠€伙紙鍖€閫熻椹讹級
  鈫?妫€娴嬪埌鐤戜技鐞?鈫?鍋滆溅 鈫?鍦嗗舰楠岃瘉锛堟鏃跺彲鐢ㄦ洿寮虹殑楠岃瘉锛?  鈫?纭涓虹悆 鈫?瑙嗚浼烘湇杩借釜鍓嶈繘锛堟瘡甯т慨姝ｆ柟鍚戯級
  鈫?area 杈惧埌闃堝€?鈫?鍚姩鏀堕泦
  鈫?鎹″畬 鈫?鍘熷湴杞湀鎵句笅涓€涓?鈫?瓒呮椂鍥炵幆绾?```

### 妫€娴嬬瓥鐣?绾舰鐘舵娴嬶紙find_circles锛? 澶氬抚纭锛堣繛缁?3 甯х‘璁わ級锛屼笉渚濊禆棰滆壊銆?鏈潵鍙湪姝ゅ熀纭€涓婂崌绾т负棰滆壊+褰㈢姸铻嶅悎楠岃瘉銆?
### 瑙嗚浼烘湇
姣忓抚鏍规嵁 cx-160 鍋忓樊瀹炴椂淇妯Щ鏂瑰悜锛岄棴鐜帶鍒躲€?
## 鏂囦欢娓呭崟

### 浠撳簱鏍圭洰褰?- README.md              鈥?椤圭洰鏂囨。
- .gitignore             鈥?Git 蹇界暐閰嶇疆
- LICENSE                鈥?MIT 璁稿彲璇?
### openmv/
- main.py                鈥?鍏ュ彛锛堥湇澶渾妫€娴?+ 澶氬抚纭 + 涓插彛鍙戦€侊級
- config.py              鈥?鍙傛暟閰嶇疆妯℃澘锛堝綋鍓嶆湭浣跨敤锛?- ball_detector.py       鈥?妫€娴嬪櫒妯℃澘锛堝綋鍓嶆湭浣跨敤锛?- vision_config.py       鈥?棰滆壊闃堝€奸厤缃紙宸插純鐢級

### stm32/Core/
- Inc/main.h             鈥?涓荤▼搴忛厤缃紙寮曡剼瀹氫箟妯℃澘锛?- Inc/uart_protocol.h    鈥?$BALL 鍗忚瑙ｆ瀽鍣ㄦ帴鍙?- Inc/robot_control.h    鈥?楹﹀厠绾冲杞姸鎬佹満鎺ュ彛
- Inc/motor_control.h    鈥?鍥涜疆鐙珛鐢垫満鎺ュ彛
- Src/main.c             鈥?HAL 闆嗘垚妗嗘灦锛堜富寰幆涓茶仈锛?- Src/uart_protocol.c    鈥?鍗忚瑙ｆ瀽瀹炵幇
- Src/robot_control.c    鈥?楹﹁疆杩愬姩瀛?+ 6 绉嶇姸鎬佸喅绛?- Src/motor_control.c    鈥?鐢垫満鎶借薄锛圚AL 濉厖寰呭畬鎴愶級

### protocol/
- uart_protocol.md       鈥?閫氫俊鍗忚瑙勮寖

### docs/
- hardware_connections.md    鈥?閫氱敤鎺ョ嚎鍙傝€?- hardware_pin_template.md   鈥?寮曡剼閰嶇疆妯℃澘

## 鍙傝€冮摼鎺?- 鍊熼壌椤圭洰锛歨ttps://github.com/ethqunzhong/findball-opencv
- 椤圭洰浠撳簱锛歨ttps://github.com/ylk23/pingpong-ball-robot
- OpenMV 瀹樻柟鏂囨。锛氭湰鍦颁綅浜?D:\OpenMV\share\qtcreator\html\锛堢绾垮彲鐢級
- Blob API锛欴:\OpenMV\share\qtcreator\html\_sources\library\omv.image.Blob.rst.txt
- Circle API锛欴:\OpenMV\share\qtcreator\html\_sources\library\omv.image.Circle.rst.txt
- Image API锛欴:\OpenMV\share\qtcreator\html\_sources\library\omv.image.Image.rst.txt

## 浣跨敤鐨勫伐鍏峰畨瑁呰矾寰?- OpenMV IDE: D:\OpenMV
- GitHub CLI: D:\gh-cli\bin
- PuTTY: D:\putty.exe
- plink: D:\plink.exe
- 椤圭洰鏈湴璺緞: C:\Users\yangl\Desktop\OpenMV