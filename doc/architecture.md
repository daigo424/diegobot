# ノード・launch・処理の流れ

どのノードがどこで動き、どのlaunchから起動され、チャットの一言がどのノードを順に通るかをまとめる。

## 1. どこで何が動くか

```mermaid
flowchart LR
    subgraph App["スマホのアプリ (Flutter)"]
        Chat["チャットのタブ"]
        Tabs["テレオペ・カメラ・地図のタブ"]
    end

    subgraph DevPC["開発機 (GPU)"]
        Dify["Dify<br/>(Claude Sonnet)"]
        subgraph C1["diegobot_container"]
            RT["robot_tools<br/>(HTTP→ROS)"]
            BS["behavior_server<br/>探す・近づく・下がる"]
            MP["manipulator<br/>つかむ・置く"]
            MG["move_group<br/>(MoveIt)"]
            VP["vla_pick<br/>(PICK=vla)"]
            NAV["nav_manager / nav_map<br/>slam_toolbox・AMCL・Nav2"]
        end
        subgraph C2["diegobot_perception"]
            OF["object_finder<br/>head_object_finder"]
            OR["object_resolver"]
            OD["object_detector (任意)"]
        end
        PS["policy_server.py<br/>(SmolVLA / ACT)"]
        RB["rosbridge"]
    end

    subgraph Pi["Raspberry Pi 4B"]
        Base["diegobot_base<br/>robot_state_publisher・EKF・スキャンの統合"]
        Arm["diegobot_arm<br/>ros2_control (アーム・首・グリッパー)"]
        Cam["diegobot_gemini (頭部)<br/>diegobot_hp60c (手首)"]
        Lidar["diegobot_lidar_front_right<br/>diegobot_lidar_rear_left"]
        Agent["diegobot_micro_ros_agent"]
    end

    ESP32["ESP32<br/>モーター・エンコーダ・IMU"]

    Chat -- "HTTP /v1/chat-messages" --> Dify
    Dify -- "HTTP (OpenAPIのツール)" --> RT
    Tabs -- "WebSocket" --> RB
    RT -- "アクション" --> BS & MP & VP & NAV
    BS & MP -- "サービス /find" --> OF
    BS -- "サービス /resolve" --> OR
    BS & MP -- "/move_action" --> MG
    VP -- "TCP" --> PS
    MG & MP & VP -- "FollowJointTrajectory" --> Arm
    BS & NAV -- "/cmd_vel" --> Agent
    Agent -- "シリアル (micro-ROS)" --> ESP32
    Cam -- "画像・深度" --> OF
```

開発機とラズパイは同じネットワークにいて、ROS 2(DDS)のトピック・サービス・アクションはどちらで動くノードからも同じ名前で見える。重い処理(物体検出・MoveIt・Nav2・VLAの推論)は開発機、センサーとモーターに直接つながる処理はラズパイに置いている。

## 2. makeのコマンド → launch → ノード

rclpyのノードは、`setup.py`の`entry_points`(`'nav_map = amr_navigation.nav_map:main'`など)から`colcon build`が実行ファイルを作り、launchの`Node(package=..., executable=...)`や`ros2 run`がそれをプロセスとして起動する。どちらから起動しても、最後に呼ばれるのは各ファイルの`main()`。

```mermaid
flowchart LR
    subgraph make["make のコマンド"]
        mPer["perception"]
        mBeh["behaviors"]
        mRT["robot-tools"]
        mVLA["vla-pick"]
        mNM["nav-manager"]
        mMap["nav-map"]
        mRun["nav-run"]
        mAgent["robot-agent / server-up"]
    end

    subgraph launch["launch"]
        lPer["perception.launch.py"]
        lBeh["behaviors.launch.py"]
        lMan["manipulation.launch.py"]
        lMG["move_group.launch.py<br/>moveit_rviz.launch.py"]
        lMap["mapping.launch.py"]
        lNav["navigation.launch.py"]
    end

    subgraph nodes["ノード"]
        nPer["component_container (点群)<br/>object_finder ×2<br/>object_resolver<br/>object_detector"]
        nBS["behavior_server"]
        nMP["manipulator"]
        nMG["move_group"]
        nRT["robot_tools"]
        nVP["vla_pick<br/>(+ policy_server.py)"]
        nNM["nav_manager"]
        nMapN["slam_toolbox<br/>nav_map"]
        nNavN["nav_map・amcl<br/>controller / planner / bt_navigator<br/>lifecycle_manager"]
    end

    mPer --> lPer --> nPer
    mBeh --> lBeh --> nBS
    lBeh -- include --> lMan --> nMP
    lMan -- include --> lMG --> nMG
    mRT -- "ros2 run" --> nRT
    mVLA -- "ros2 run" --> nVP
    mNM -- "ros2 run" --> nNM
    nNM -- "アプリの指示で起動し直す" --> lMap & lNav
    mMap --> lMap --> nMapN
    mRun --> lNav --> nNavN
    mAgent -. "まとめて起動" .-> mPer & mBeh & mRT
    mAgent -. "PICK=vla" .-> mVLA
    mAgent -. "NAV=1" .-> mNM
```

ラズパイ側は、docker composeの各コンテナの起動コマンドがそのままlaunchになっている。

| コンテナ | 起動するもの | 主なノード |
|---|---|---|
| `diegobot_base` | `base.launch.xml` | robot_state_publisher、EKF(robot_localization)、2つのLiDARのスキャンの絞り込みと統合(laser_filters) |
| `diegobot_arm` | `arm_bringup.sh` → `arm.launch.xml` | ros2_control_node と各コントローラ、待機姿勢へ動かす`move_arm_to_standby.py` |
| `diegobot_gemini` | `gemini_335l.launch.py` | 頭部のRGB-Dカメラ |
| `diegobot_hp60c` | `nuwa_hp60c.launch.py` | 手首のRGB-Dカメラ(画像の回転・圧縮をコンポーネントで同じプロセスに載せる) |
| `diegobot_lidar_*` | `lidar.launch.xml` | LiDARのドライバー(落ちたら2秒後に起動し直す) |
| `diegobot_micro_ros_agent` | `micro_ros_agent` | ESP32とROS 2の間の中継 |

## 3. チャットから「赤い積み木を取って、青い積み木のそばに置いて」

LLMはツールを1つずつ呼び、結果を見て次を決める。robot_toolsは各ツールをROSのアクションにし、終わるまで待ってから結果を返す。

```mermaid
sequenceDiagram
    autonumber
    actor User as 利用者
    participant App as アプリ
    participant Dify as Dify (LLM)
    participant RT as robot_tools
    participant BS as behavior_server
    participant PER as object_finder / object_resolver
    participant MP as manipulator (MoveIt)
    participant VP as vla_pick
    participant HW as ラズパイ (車体・アーム)

    User->>App: 「赤い積み木を取って、青い積み木のそばに置いて」
    App->>Dify: POST /v1/chat-messages (ストリーム)
    Dify->>Dify: システムプロンプトとツールの説明から approach → pick → approach → place と決める

    Dify->>RT: POST /approach {queries:[block,cube], color:red}
    RT->>RT: 覚えている対象を捨てる (TargetMemory.drop)
    RT->>BS: アクション /behavior_server/approach
    loop 見つかるまで首を振る・車体を回す
        BS->>PER: サービス /head_object_finder/find
        PER-->>BS: 候補 (位置・色・スコア)
    end
    BS->>HW: /cmd_vel で近づき、手首カメラで測り直す
    BS-->>RT: SUCCESS + 物の位置 (odom基準)
    RT->>RT: 位置を覚える (TargetMemory.keep)
    RT-->>Dify: {success:true, status:SUCCESS, object:{...}}

    Dify->>RT: POST /pick {queries:[block,cube], color:red}
    RT->>RT: 覚えた位置を取り出す (TargetMemory.take)
    alt PICK=moveit、または縦長の物・名前で指定した物
        RT->>MP: アクション /manipulator/pick
        MP->>PER: サービス /object_finder/find (手首カメラ)
        MP->>MP: 5関節のIKを自前で解く (真上から・横から)
        MP->>HW: move_group で計画 → FollowJointTrajectory・GripperCommand
        MP-->>RT: SUCCESS / OUT_OF_REACH / GRASP_FAILED …
    else PICK=vla
        RT->>VP: アクション /vla/pick
        VP->>VP: 画像と関節角度を policy_server へ送り、返った動作を繰り返し実行する
        VP->>HW: FollowJointTrajectory
        VP-->>RT: SUCCESS / GRASP_FAILED …
    end
    RT-->>Dify: 結果

    opt OUT_OF_REACH・NOT_FOUND (近すぎる)
        Dify->>RT: POST /back_up
        RT->>BS: アクション /behavior_server/back_up (覚えた位置は捨てない)
        Dify->>RT: POST /pick (同じ引数でもう一度)
    end

    Dify->>RT: POST /approach {color:blue}
    RT->>BS: アクション /behavior_server/approach
    BS-->>RT: SUCCESS
    RT-->>Dify: 結果
    Dify->>RT: POST /place
    RT->>MP: アクション /manipulator/place
    MP-->>RT: SUCCESS
    RT-->>Dify: 結果
    Dify-->>App: 「赤い積み木を青い積み木の横に置きました」
    App-->>User: 表示
```

## 4. 1つのツールの呼び出しの中で、スレッドがどう待つか

robot_toolsはHTTPを受けるスレッドとROSのコールバックを回すスレッドが別になっている。HTTPのスレッドがアクションの結果を待っている間に、ROSのスレッドが結果を受け取って知らせる。

```mermaid
sequenceDiagram
    participant Dify as Dify
    participant H as HTTPのスレッド<br/>(FastAPI)
    participant E as ROSのスレッド<br/>(MultiThreadedExecutor)
    participant S as アクションサーバー<br/>(behavior_server など)

    Dify->>H: POST /approach
    H->>H: lock を取る (取れなければ 409)
    H->>S: send_goal_async(goal)
    H->>H: wait: threading.Event を待つ (最大15秒)
    S-->>E: ゴールを受け付けた
    E->>H: future の完了 → Event.set()
    H->>S: get_result_async()
    H->>H: wait: 結果を待つ (最大300秒)
    Note over S: 車体を動かす(数十秒)
    S-->>E: 結果
    E->>H: future の完了 → Event.set()
    H->>H: error_code を名前に直す・lock を外す
    H-->>Dify: {success, status, message, object}
```

同じ待ち方をノードのコールバックの中でする場合(behavior_serverがMoveItやobject_finderを呼ぶ時など)は、待つコールバックと結果を受けるコールバックが同時に動けるよう、`MultiThreadedExecutor`と`ReentrantCallbackGroup`を使う。1つのスレッドで順に処理する`rclpy.spin(node)`では、待っているコールバックがスレッドを塞ぎ、結果を受けるコールバックに順番が回らずに止まる。

## 5. ノードの起動と終わり方

```mermaid
flowchart TD
    A["main()"] --> B["rclpy.init()"]
    B --> C["node = NavMap() など"]
    C --> D["MultiThreadedExecutor に add_node"]
    D --> E["executor.spin()<br/>購読・タイマー・アクションのコールバックを回す"]
    E -- "Ctrl+C (launchが各プロセスへSIGINT)" --> F["KeyboardInterrupt / ExternalShutdownException は普通の停止として無視"]
    F --> G["finally: 車体を動かすノードは速度0の Twist を送る"]
    G --> H["destroy_node()"]
    H --> I["rclpy.try_shutdown()<br/>(Ctrl+Cで閉じ済みでもエラーにしない)"]
```
