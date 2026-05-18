# HW3 Inverse Kinematics Report Draft

> TODO(Windows): 在 Windows 視覺測試完成後，把本草稿中的 TODO 觀察補齊，並輸出成 `report.pdf`。

## Question: Local Coordinates and Global Coordinates

在這份作業中，global coordinate 可以理解成整個場景共用的固定世界座標。畫面中的 target ball、骨架每個 bone 的 `start_position` 和 `end_position`，都是最後被 forward kinematics 算到世界空間後的位置。也就是說，不管某個 bone 在骨架階層裡有多少 parent，它顯示在畫面上的位置都可以用 global coordinate 描述。

Local coordinate 則是每根骨頭自己的座標系。ASF 檔案中的 bone direction、axis、DOF 和 joint limit 都和 bone local frame 有關。AMC motion 裡讀到的 rotation 也是各 bone 相對於自己 local axes 的 Euler rotation。Forward kinematics 會從 root 開始，把 parent 的 global rotation、bone 的 neutral-pose transform，以及目前 frame 的 local rotation 一層一層乘起來，最後得到該 bone 在 global coordinate 中的位置與方向。

因此 IK 實作時需要特別注意兩種座標的轉換：target 和 end effector error 是 global position error；但是真正修改的姿勢參數是 bone 的 local Euler rotation。Jacobian 公式中的旋轉軸要取目前 bone local axes 轉到 global 後的方向，而 CCD 算出 global rotation delta 後，也必須轉回 bone local frame 才能寫回 posture。

## Implementation

本次實作主要完成 `src/simulation/kinematics.cpp` 中五個 TODO。

`IKConverged()` 會檢查每條 chain 的 end effector 是否接近對應 target。每條 joint chain 的第 0 個 joint 是 end effector，因此我比較 `targets[i]` 與 `jointChains[i][0]` 的 3D 距離，若所有距離都小於 `kConvergeEpsilon = 1e-3`，就視為收斂。

`clampBoneRotation()` 負責套用 ASF 中的 DOF 與 rotation limit。如果某個軸沒有 rotation DOF，該軸 rotation 直接設為 0；如果有 DOF，則把角度 clamp 到該 bone 的 min/max limit。這可以避免 IK solver 產生骨架不合法的姿勢。

`pseudoInverseLinearSolver()` 使用 Eigen 的 `JacobiSVD` 做 Moore-Penrose pseudo-inverse，解 `Jx ~= target` 的 least-squares 問題。對太小的 singular value 使用 threshold 過濾，避免接近 singular configuration 時產生過大的角度更新。

Jacobian IK 使用 position-only constraint。對每個 bone 的每個 rotation DOF，我依照 `acclaim_FK_IKnote.pdf` Eq. 43 建立 Jacobian column：

```text
dTe / dtheta_i = u_i x (Te - Ti)
```

其中 `u_i` 是目前 bone local axis 轉到 global coordinate 後的旋轉軸，`Te` 是 end effector position，`Ti` 是該 bone 的 proximal joint position。求得角度增量後乘上 `kJacobianIKStepSize = 0.3`，從 radians 轉成 degrees，寫回 posture，套用 joint limit，最後重新 forward kinematics。

CCD IK 每次從 end effector 往 root 方向逐個 bone 調整。對每個 bone，先計算從該 bone pivot 指向目前 end effector 的向量，以及從 pivot 指向 target 的向量；兩者的 cross product 與 dot product 可以得到 global rotation axis 和 angle。接著把 global desired rotation 轉回該 bone 的 local frame，轉成 ZYX Euler angles 後 clamp 到合法 DOF/limits。每次套用實際 clamp 後的 rotation 都會重新 forward kinematics，讓下一個 bone 使用最新的 end effector 位置。

對 body/base 的處理保留模板原本設計：每次 FK 後，如果是主要 chain，會用 `currentBasePos - jointChain[boneNum]` 修正 root translation，避免 IK 過程中 body base 漂移。

## Discussion

TODO(Windows): 補上實際測試後的觀察。建議至少測以下組合：

- `kJacobianIKStepSize = 0.1`
- `kJacobianIKStepSize = 0.3`
- `kJacobianIKStepSize = 0.6`
- `kCCDIKStepSize = 0.1`
- `kCCDIKStepSize = 0.3`
- `kCCDIKStepSize = 0.6`

預期上，較小的 step size 會比較穩定但收斂較慢；較大的 step size 會比較快，但可能 overshoot 或 jitter。實際 report 請以 Windows 測到的畫面為準。

TODO(Windows): 補上 Jacobian 與 CCD 的差異觀察。可以從以下方向寫：

- Jacobian IK 會同時考慮 chain 上多個 DOF，因此姿勢變化通常比較分散、平滑。
- CCD IK 是逐 bone 旋轉，實作直覺、每一步都讓 end effector 往 target 靠近，但可能比較容易出現局部折角或受 joint limit 影響而卡住。
- 當 target 接近可達範圍邊界時，兩種方法都可能受 DOF 和 joint limits 限制，無法完全到達 target。

## Bonus

本次 non-bonus 版本尚未實作 FABRIK。Post-video update 提到 unconstrained single-chain FABRIK 可作為 +20% bonus，但目前先保留到後續階段處理。

## Miscellaneous

目前核心 IK 實作只修改 `src/simulation/kinematics.cpp`。

TODO(Windows): 如果後續為了修正 Windows 或 Mac 滑鼠 picking 而修改 `InverseKinematics/main.cpp`，請在這裡補一句說明，並在提交 zip 中加入該檔案。

