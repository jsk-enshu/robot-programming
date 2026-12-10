(ai-agents)=
# 自分の AI (Codex・Antigravity・Claude Code) で演習を進める

2026 年度の演習で使った AI TA ({doc}`ai-ta`) は，サーバーを止めたので使えない．
代わりに，自分のアカウントで使える AI のコーディングエージェント，

- **Codex** (OpenAI)
- **Antigravity** (Google)
- **Claude Code** (Anthropic．AI TA の中身もこれだった)

のどれかを使えば，AI TA とほぼ同じことができる．
AI TA がしていたのは「演習資料を読んで答える」「プログラムを書いて Gazebo で動かして確かめる」の 2 つで，
どちらも，**資料の場所とルールを書いたファイル (`AGENTS.md`) を作業フォルダに置いておけば**，これらの AI にもできる．

さらに，演習の 1・2 日目は Gazebo (シミュレータ) だけで最後まで進められる．
**ロボットが手元に無くても，Ubuntu の PC が 1 台あれば，まずシミュレーションだけで演習を一通りやってみることができる．**
実機は，シミュレーションで動いたプログラムを持って，あとで TA と一緒に動かせばよい．

```{note}
このページのやり方は，演習の当日に AI TA が使えない人，演習の前後に自分の PC で予習・復習したい人，演習を受けていない人に向けたものである．
AI の料金は自分のアカウントの契約で決まる (演習からは出ない)．
```

```{important}
**高校生 (18 歳未満) は Codex を使う．**
Antigravity と Claude Code は 18 歳未満は使えない (それぞれの規約)．
Codex は ChatGPT の無料のアカウント (Free) でも使える (使える量には上限がある)．18 歳未満は保護者の同意が要る．
```

## 必要なもの

- Ubuntu 24.04 と ROS 2 Jazzy ({doc}`ros2-jazzy-installation`)
- {doc}`../environment-setup` の「初回環境構築」と「ビルド」(「AI TA の設定」は飛ばしてよい)
- Codex・Antigravity・Claude Code のどれか 1 つと，それを使えるアカウント (高校生は Codex と ChatGPT の無料のアカウント)
- 画像を開くソフト `feh` (`sudo apt install -y feh`)．AI が保存した画像を開くのに使う
- GPU は無くてもよい．Gazebo が重いときは `render_sensors:=false` (カメラなし) や `gui:=false` (画面なし) で起動する ({doc}`gazebo-sim`)

ロボット・ジョイスティック・カメラ (D405)・USB シリアルアダプタは要らない．
`ros-jazzy-realsense2-camera` や udev ルールは実機のためのものなので，入れなくても Gazebo は動く．

## AI を入れる

どれか 1 つでよい．迷ったら，無料のアカウントでも使えて年齢の制限がいちばんゆるい Codex にする．インストールの方法は変わることがあるので，うまくいかなければ各ツールの公式の資料を見ること．

| | 入れ方 (Ubuntu) | 起動 | 最初に読むルールのファイル | 無料で使えるか・年齢 |
| --- | --- | --- | --- | --- |
| Codex | `curl -fsSL https://chatgpt.com/codex/install.sh \| sh` | `codex` | `AGENTS.md` | ChatGPT の Free でも使える．13 歳以上 (18 歳未満は保護者の同意) |
| Claude Code | `curl -fsSL https://claude.ai/install.sh \| bash` | `claude` | `CLAUDE.md` (無ければ `AGENTS.md`) | 有料のプランが要る．18 歳以上 |
| Antigravity | エディタ (IDE) は [antigravity.google/download](https://antigravity.google/download) から．ターミナルで使う CLI は `curl -fsSL https://antigravity.google/cli/install.sh \| bash` | IDE を開く / `agy` | 最初のメッセージで `AGENTS.md` を読むように頼む | 個人の Google アカウントの無料プランで使える．18 歳以上 |

- どれも初めて起動したときに，ブラウザでアカウントにログインする．
- `command not found` と出たら `~/.local/bin` が PATH に入っていない．`echo 'export PATH=$HOME/.local/bin:$PATH' >> ~/.bashrc` をしてから `source ~/.bashrc` する．
- Claude Code は，作業フォルダやその上に `CLAUDE.md` が無ければ `AGENTS.md` を読む．読んでいないようなら，`echo '@AGENTS.md' > ~/enshu/CLAUDE.md` で `CLAUDE.md` から読み込ませる．

(ai-agents-agents-md)=
## 作業フォルダとルールのファイル (`AGENTS.md`) を作る

プログラムを置くフォルダ `~/enshu` を作り，そこに AI へのルールを書いた `AGENTS.md` を置く．
AI はこのフォルダで起動すると，最初にこのファイルを読む．
下をそのままターミナルに貼れば作れる (中身は自分で書き換えてよい)．

````{code-block} console
$ mkdir -p ~/enshu
$ cat > ~/enshu/AGENTS.md << 'EOF'
# 知能ロボット行動プログラミング演習 (Jedy) の作業フォルダ

あなたはこの演習の TA として，受講者と一緒にプログラムを作る．

## 資料
- 演習資料は ~/ros2_ws/src/robot-programming/docs にある (Markdown)．答える前に，関係するページを必ず読む．
  - 1 日目: robot-programming-1-2026.md (台車・腕と首・カメラ・認識・声)
  - 2 日目: robot-programming-2-2026.md (自分で作る行動)
  - 3 日目: robot-programming-3-2026.md (メカトロボット)
  - 付録: tips/ (gazebo-sim.md, skrobot-ik.md, troubleshooting.md など)
- 資料と違うやり方 (別の apt リポジトリを足す，パッケージを消す，sudo で何かを入れる) は勧めない．必要なら先に理由を説明して許可を取る．

## 環境
- Ubuntu 24.04, ROS 2 Jazzy．ワークスペースは ~/ros2_ws．
- どのターミナルでも最初に source ~/ros2_ws/install/setup.bash と export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST が要る．
- プログラムは ~/enshu に置き，$(ros2 pkg prefix jedy_skrobot)/share/jedy_skrobot/venv/bin/python で実行する (ふつうの python3 では動かない)．

## シミュレーションだけで進める
- 実機は使わない．ロボットは Gazebo (ros2 launch jedy_bringup jedy_gazebo.launch.py) だけ．
- jedy_fullbody_all.launch.py (実機の launch) は起動しない．
- ロボットに動きを送る前に，ros2 node list で actuo_bus_node (実機のノード) が無いことを確かめる．あれば止まって受講者に聞く．
- Gazebo が止まらず残ったら pgrep -af "gz sim" で確かめ，pkill -9 -f "gz sim" で止める．

## 進め方
- 受講者が自分で理解できるように，何をしたか・なぜそうしたかを短く説明する．答えのコードだけを渡さない．
- 書いたプログラムは Gazebo で実際に動かして確かめてから「できた」と言う．確かめていないことは確かめていないと言う．
- 姿勢やカメラの画像は，画像に保存して feh で開き，目で確かめられるようにする．
- エラーは，最後の数行だけでなく全文と，その前に打ったコマンドを見て原因を考える．
EOF
````

- 演習資料の場所が違う人 (`~/robot-programming` に clone した人など) は，`~/ros2_ws/src/robot-programming/docs` の部分を書き換える．
- 書いたルールが読まれたかは，AI を起動して「`AGENTS.md` に何が書いてあるか 3 行で教えて」と聞けば分かる．

## 起動する

tmux ({doc}`byobu`) で，Gazebo と AI を別のウィンドウに分けると見やすい (入っていなければ `sudo apt install -y tmux`)．

```{code-block} console
$ tmux
$ ros2 launch jedy_bringup jedy_gazebo.launch.py box:=true   # 1 つ目のウィンドウ
```

`Ctrl-b` を押して離してから `c` を押すと新しいウィンドウができる．そこで `~/enshu` に移って AI を起動する (`Ctrl-b` のあと `n` / `p` でウィンドウを行き来する)．

```{code-block} console
$ cd ~/enshu
$ codex      # Codex のとき
$ claude     # Claude Code のとき
$ agy        # Antigravity の CLI のとき
```

- `~/enshu` は git のリポジトリではないので，Codex は最初に「このフォルダを信頼するか」を聞く．信頼する方を選ぶ (選ばないと動かない．Codex 0.175 で確かめた)．

Antigravity の IDE を使うときは，フォルダとして `~/enshu` を開き，エージェントの欄に最初に「`AGENTS.md` を読んでから手伝ってください」と書く．

```{tip}
AI がコマンドを実行したりファイルを書き換えたりするときに，毎回確認を求めるか，確認なしで進めるかを選べる (ツールごとに名前や切り替え方が違う)．
最初は **毎回確認する設定**で使い，AI が何をしようとしているかを読んでから許可するとよい．
シミュレーションだけなら，間違えても壊れるのは Gazebo の中のロボットだけである ({ref}`gazebo-robot-reset`)．
```

## シミュレーションだけで進める道順

| 日 | Gazebo だけでできること | 実機が要るもの |
| --- | --- | --- |
| {doc}`1 日目 <../robot-programming-1-2026>` | 台車・腕と首・カメラ・認識・声のチェックポイントすべて．起動は `jedy_gazebo.launch.py box:=true` | 「実機 (RCB-4mini)」の節 |
| {doc}`2 日目 <../robot-programming-2-2026>` | 計画を書く，作る，「チェックポイント: シミュレータ」まで | 「実機で動かす」の節 |
| {doc}`3 日目 <../robot-programming-3-2026>` | 課題5 (MuJoCo で歩き方を強化学習で学習する)，課題9 (自分のロボットの URDF を作って RViz で見る) | 本編 (Arduino とサーボとセンサの回路教材) |

- 1 日目の `ri.ask` / `ri.point` (画像を AI に聞く) は，AI TA の代わりに自分の Google AI Studio のキーで使う ({ref}`vlm-google-ai-studio`)．無料だが 1 日 20 回まで，18 歳以上．
  18 歳未満の人はこの部分を飛ばす．「チェックポイント: カメラ」は `ri.what_do_you_see` などで行えるので，飛ばしても 1 日目は終えられる．
- 声は，PC のスピーカーとマイクを使うので，実機が無くてもそのまま試せる．
- Gazebo に無いもの (ペットボトル・手のジェスチャ・手を挙げる人) は，PC の Web カメラで代わりに試せる (認識のノードを `image_topic:=/image_raw` で起動する．{doc}`../robot-programming-2-2026` の「チェックポイント: シミュレータ」)．
- ROS も入れずにまず触ってみたいときは，ブラウザだけで Jedy を動かせる [scikit-robot-web](https://iory.github.io/scikit-robot-web/) がある．

### 頼み方の例

資料の節の名前を出して頼むと，AI はその節を読んでから進める．
「答えを書いて」ではなく，「一緒に」「説明しながら」と頼むと，自分で理解しながら進めやすい．

1 日目，台車のチェックポイント:

```{code-block} text
1 日目の資料 (robot-programming-1-2026.md) の「台車を動かす」を一緒に進めたいです．Gazebo は起動してあります．
まず何をすればよいかを説明し，私が ipython で打つコードを 1 つずつ示してください．
最後に，チェックポイントの条件を満たしたかを一緒に確かめてください．
```

1 日目，逆運動学 (AI TA の {ref}`ai-ta-interactive` と同じ頼み方):

```{code-block} text
Gazebo で Jedy を動かしています (実機は使っていません)．右手を今の位置から前に 5 cm，上に 5 cm 動かす逆運動学を解いて，
解いた姿勢を ~/enshu/ik.png に描いて feh で開いてから，その姿勢を Gazebo のロボットに 3 秒で送ってください．
送ったあとの実際の姿勢も ~/enshu/ik_after.png に描いて feh で開き，目標とのずれを教えてください．
```

2 日目，自分の作品:

```{code-block} text
2 日目の資料 (robot-programming-2-2026.md) の課題で，「赤い箱を見つけたら近づいて手を振る」を作りたいです．
資料の「計画を書く」の形で計画を一緒に書いてから，~/enshu/wave.py を小さく作って 1 つずつ Gazebo で動かして確かめてください．
最後に，Gazebo を起動し直して 2 回続けて最後まで動くかを確かめてください．
```

```{important}
AI が「できた」と言っても，**Gazebo の画面を自分の目で見て**確かめる．
AI が書いたプログラムは `~/enshu` に残るので，分からないところは「このプログラムの 20〜30 行目を説明して」と聞く．
チェックポイントの説明を自分の言葉でできなければ，そこはまだ終わっていない．
```

## エラーが出たとき (`ta fix` の代わり)

AI TA の `ta fix` は，エラーの前後の情報を自動で集めていた．自分の AI では次のようにする．

- **AI 自身にコマンドを実行させる．** エージェントはターミナルのコマンドを実行できるので，「`colcon build` が失敗します．実行してエラーを見て，原因を調べてください」と頼むのがいちばん確実である．
- **自分で実行したコマンドのエラーは全文を貼る．** 最後の 1 行だけでなく，そこまでに何をしたかも書く．
- `colcon build` のエラーの全文は `~/ros2_ws/log/latest_build/<パッケージ名>/stderr.log` にある．「このファイルを読んで」と頼めばよい．
- launch のログは `~/.ros/log/` にある．
- tmux の画面の過去の分は `tmux capture-pane -p -S - > ~/enshu/screen.txt` でファイルにできる．
- 作業を始める前に `script -f ~/enshu/debug.log` を実行しておくと，そのターミナルの入出力が全部残る (終わったら `exit`)．

AI は，資料と違うやり方 (別の apt リポジトリを足す，パッケージを消す，など) を勧めることがある．
`sudo` や `apt` で何かを足したり消したりする前に，{doc}`troubleshooting` を見る．

(ai-agents-tried)=
## 試した結果 (2026 年 12 月)

このページの手順を，Ubuntu 24.04 と ROS 2 Jazzy だけが入った環境 (Docker のコンテナ) で最初から行い，Codex に頼んで確かめた．

- {doc}`../environment-setup` の「初回環境構築」と「ビルド」は，そのまま通った (ビルドは 14 分)．
- Codex (0.175．ChatGPT の無料のアカウント) と Claude Code は，上の「AI を入れる」のコマンドで入った．
- `AGENTS.md` はこのページのとおりに作り，Gazebo は `box:=true gui:=false` で起動した．
- Codex は確認なしで進める設定で動かした (人が見ていない試験のため．自分で使うときは，最初は毎回確認する設定にする)．

| 頼んだこと | Codex がしたこと | 結果 |
| --- | --- | --- |
| 1 日目「チェックポイント: 台車」の 1 番 (このページの「頼み方の例」とほぼ同じ文) | 資料と `jedy_skrobot` を読み，`~/enshu/square.py` を書いて Gazebo で実行した．動かす前に `actuo_bus_node` が無いことを確かめた (`AGENTS.md` のルール) | オドメトリで 1 辺 0.298 m，始点とのずれ 0.002 m と報告した．Gazebo の中のロボットの本当の位置を別に測っても，30 cm × 30 cm の四角形で，始点とのずれは 1 cm だった．使ったのは約 4.5 万トークンで，無料のアカウントの上限には当たらなかった |
| 2 日目「赤い箱を見つけたら近づいて手を振る」(このページの「頼み方の例」の文に，「計画は自分で決めて `~/enshu/plan.md` に残して」と足した) | 資料の「計画を書く」の形で `plan.md` を書き，認識のノード (`recognition.launch.py`) を起動して，`~/enshu/wave.py` を「見つける」「近づく」「手を振る」の段階ごとに Gazebo で試した．赤い物を `ri.what_do_you_see(['赤いもの'])` で見つけ，深度で位置を測りながら 16 cm ずつ近づき，箱の手前 45 cm で止まって右腕を振る．Gazebo を起動し直して 2 回続けて実行した | 2 回とも最後まで動いたと報告した．Gazebo と認識のノードを起動し直して 2 回実行すると，2 回とも箱の中心から前に 0.56 m (箱の手前の面から約 0.49 m)，横のずれ 1.6 cm の所で止まり，右腕を振った．使ったのは約 10 万トークンで，これも上限には当たらなかった |

Codex はオドメトリだけで「四角形になった」と確かめた．Gazebo のオドメトリは送った速度どおりのきれいな値になる ({doc}`../robot-programming-1-2026` の「チェックポイント: 台車」) ので，
**本当にそう動いたかは Gazebo の画面で自分の目で見る**．AI に「Gazebo の画面ではどう確かめればよいか」と聞くのもよい．

ほかに気づいたこと:

- Codex が終わったあと，Codex が起動した Gazebo のうち `gz sim` だけが残っていた ({doc}`gazebo-sim` の「Gazeboが終わらずに残ったとき」と同じ)．次に起動する前に `pgrep -af "gz sim"` で確かめる．
- `feh` が入っていなかったので，Codex は画像を開けなかった．`AGENTS.md` のとおり画像を開いてほしいときは，先に `sudo apt install -y feh` で入れておく．

## 注意

- **キーやパスワードを AI に渡さない．** Google AI Studio のキーなどを書いたファイルを AI に読ませたり，チャットに貼ったりしない．
  AI に送ったものは，それぞれの会社のサーバーに送られる．何がどう扱われるかは，使うツールの規約を確かめること．
- **実機に移るときは，`AGENTS.md` の「シミュレーションだけで進める」を書き換える前に**，{doc}`../robot-programming-2-2026` の「実機に出す前のチェック」を自分で確かめる．
  実機を動かすときは必ずもう 1 人がそばにいて，危ないときにすぐ電源を切れるようにする．
  AI に実機のコマンドを確認なしで実行させない．
- 演習で AI を使うこと自体は勧めている ({doc}`../winter-overview` の「AI をどんどん使う」)．
  ただし任せきりにせず，「何をしたいか」を自分で決め，「本当にそうなったか」を自分で確かめること．
  AI と一緒に実機のプログラムを作った記録 (失敗も含めて) は {doc}`ai-robot-programming` にある．

## 参考

このページのインストール方法・ルールのファイル・無料で使えるか・年齢は，2026 年 12 月に次の公式の資料で確かめた．

- Codex CLI のインストールと `AGENTS.md`: <https://github.com/openai/codex>
- Claude Code が `AGENTS.md` を読む条件 (`CLAUDE.md` が無いとき．v2.1.277 以降): <https://code.claude.com/docs/en/memory>
- Claude Code のインストール: <https://code.claude.com/docs/en/overview>
- Codex は ChatGPT の Free でも使える: <https://help.openai.com/en/articles/11369540-codex-and-chatgpt-plan-usage-limits>
- OpenAI の年齢 (13 歳以上．18 歳未満は保護者の同意): <https://openai.com/policies/terms-of-use/>
- Claude の年齢 (18 歳以上): <https://www.anthropic.com/legal/consumer-terms>
- Antigravity は 18 歳未満は使えない・個人アカウントは無料プランで使える: <https://antigravity.google/docs/faq/>
- Antigravity のダウンロード (Linux は Ubuntu 20 以降) と CLI (`agy`) のインストール: <https://antigravity.google/docs/get-started>
