

# **从像素到姿态：结合LoFTR与对极几何的相对位姿估计算法全解**

## **I. 相对位姿估计问题导论**

### **A. 目标定义：相对位姿 (Pose)**

相对位姿估计是计算机视觉中的一个基本问题。其核心目标是：给定两幅图像 $I\_1$ 和 $I\_2$，它们从两个不同的摄像机位置（或同一摄像机在不同时间的两个位置）拍摄同一静态场景，算法需要确定一个刚体变换，该变换描述了第二个摄像机坐标系相对于第一个摄像机坐标系的方位 1。

这个变换由两部分组成：

1. **旋转矩阵 $R$**：一个 $3 \\times 3$ 的正交矩阵，描述了摄像机方向上的旋转。  
2. **平移向量 $\\mathbf{t}$**：一个 $3 \\times 1$ 的向量，描述了摄像机中心（光心）的位移。

数学上，如果一个3D空间点在摄像机1坐标系下的坐标为 $\\mathbf{X}\_1$，在摄像机2坐标系下的坐标为 $\\mathbf{X}\_2$，那么它们的关系可以表示为：

$$\\mathbf{X}\_1 \= R \\cdot \\mathbf{X}\_2 \+ \\mathbf{t}$$

确定 $(R, \\mathbf{t})$ 的过程是三维重建（Structure from Motion, SfM）、即时定位与地图构建（SLAM）以及视觉定位等高级应用的基础 4。

### **B. 理论基础：对极几何**

两幅图像之间的几何关系由“对极几何”（Epipolar Geometry）来描述。这是连接两幅图像中对应点（即同一个3D空间点在两幅图像上的投影）的数学约束 7。

关键概念包括 7：

* **摄像机中心 ($O\_1, O\_2$)**：两个摄像机的投影中心（光心）。  
* **对极点 ($e\_1, e\_2$)**：一个摄像机中心在另一个摄像机成像平面上的投影。例如，$e\_1$ 是 $O\_2$ 在 $I\_1$ 上的投影。  
* **对极平面**：由两个摄像机中心 $O\_1, O\_2$ 和3D空间点 $X$ 共同定义的平面。  
* **对极线**：对极平面与两个成像平面的交线。

对极几何的核心约束是：对于 $I\_1$ 上的任意点 $\\mathbf{x}\_1$，$I\_2$ 中对应的匹配点 $\\mathbf{x}\_2$ 必须位于 $I\_2$ 上的一条特定直线 $l\_2$ 上，这条直线 $l\_2$ 被称为 $\\mathbf{x}\_1$ 的对极线。反之亦然。这种 $\\mathbf{x}\_1 \\rightarrow l\_2$ 的映射关系，正是我们用来求解位姿的数学基础。

### **C. 关键路径分野：已校准 vs. 未校准**

在求解位姿之前，必须明确一个关键前提：摄像机是否已经“校准”。这决定了我们是求解本质矩阵（Essential Matrix）还是基础矩阵（Fundamental Matrix）。

摄像机内参矩阵 $K$ (Camera Intrinsics Matrix) 描述了摄像机的内部光学特性：

$$K \= \\begin{pmatrix} f\_x & s & c\_x \\\\ 0 & f\_y & c\_y \\\\ 0 & 0 & 1 \\end{pmatrix}$$

其中，$(f\_x, f\_y)$ 是焦距（以像素为单位），$(c\_x, c\_y)$ 是主点（光心在成像平面上的投影），$s$ 是像素的倾斜因子（通常为0）8。  
**路径 1：未校准（$K$ 未知）**

* 此时，对极几何由 **基础矩阵 $F$** (Fundamental Matrix) 描述 7。  
* 它直接关联两幅图像的**像素坐标** $\\mathbf{x}\_1$ 和 $\\mathbf{x}\_2$。  
* 对极约束为：$\\mathbf{x}\_2^T F \\mathbf{x}\_1 \= 0$。  
* $F$ 是一个 $3 \\times 3$ 矩阵，具有7个自由度 11。  
* 从 $F$ 只能恢复场景的“射影重建”（Projective Reconstruction）12，这是一种扭曲的3D结构，而不是真实的欧几里得（度量）结构。

**路径 2：已校准（$K$ 已知）**

* 此时，对极几何由 **本质矩阵 $E$** (Essential Matrix) 描述 11。  
* 它关联的是**归一化图像坐标** $\\mathbf{\\hat{x}} \= K^{-1}\\mathbf{x}$ 15。  
* 对极约束为：$\\mathbf{\\hat{x}}\_2^T E \\mathbf{\\hat{x}}\_1 \= 0$。  
* $E$ 和 $F$ 之间的关系为：$E \= K^T F K$ 8。

**算法设计的核心决策点：** 用户的需求是“反推pose”，即求解度量意义上的 $R$ 和 $\\mathbf{t}$。

1. 度量位姿 $(R, \\mathbf{t})$ 被精确地编码在**本质矩阵 $E$** 中 15。$E$ 的数学定义为 $E \= \[\\mathbf{t}\]\_\\times R$（其中 $\[\\mathbf{t}\]\_\\times$ 是 $\\mathbf{t}$ 的反对称叉乘矩阵）15。  
2. $E$ 是定义在归一化图像坐标 $\\mathbf{\\hat{x}}$ 上的 11。  
3. 要从LoFTR返回的像素坐标 $\\mathbf{x}$ 得到归一化坐标 $\\mathbf{\\hat{x}}$，必须知道内参矩阵 $K$ 16。  
4. 因此，要满足用户的最终需求，算法设计**必须假设摄像机是已校准的**（即 $K$ 已知）。  
5. 这一假设决定了我们的算法路径：我们应该直接估计本质矩阵 $E$，而不是基础矩阵 $F$。  
6. $E$ 具有5个自由度（3个来自旋转，2个来自平移的单位方向）11，这意味着估计 $E$ 的最小点集是5个点，对应于**5点算法** 2。

本报告将重点设计这条已校准的路径（估计 $E$），因为它直接导向用户所需的目标 $(R, \\mathbf{t})$。未校准路径（估计 $F$）将作为替代方案进行论述。

## **II. 组件一：基于LoFTR的深度学习特征对应**

### **A. LoFTR范式：无检测器匹配**

传统的特征匹配流程（如SIFT, ORB）遵循一个分离的“检测-描述-匹配”三阶段管线 5。LoFTR (Detector-Free Local Feature Matching with Transformers) 打破了这一常规，采用了一种“无检测器”（Detector-Free）的范式 4。它在一个单一的、端到端的深度网络中，直接建立两幅图像之间的半稠密（Semi-Dense）对应关系 5。

### **B. 架构概览**

LoFTR的核心是利用Transformer架构来建模特征之间的长距离依赖关系 24。

1. **特征提取**：一个标准的CNN骨干网络（如ResNet 27）首先为两幅输入图像提取粗粒度（Coarse-Level）和细粒度（Fine-Level）的特征图（Feature Maps）28。  
2. **Transformer模块**：这是LoFTR的核心。它由一堆交替的\*\*自注意力（Self-Attention）**层和**交叉注意力（Cross-Attention）\*\*层组成 28。  
   * **自注意力**：允许*同一图像内*的特征相互“观察”，感知全局上下文 28。  
   * **交叉注意力**：允许*图像1*的特征“观察”*图像2*的特征，反之亦然。这实质上就是匹配过程 28。其结果是，LoFTR生成的特征描述符是*以两幅图像为条件*共同生成的，而不是孤立生成的 24。  
3. **从粗到精的匹配**：  
   * **粗匹配**：Transformer的输出被送入一个可微分的匹配层，该层预测一个置信度矩阵 28。在下采样的粗粒度特征图上建立匹配 5。  
   * **精细化**：对于每一个粗匹配，算法会从细粒度特征图中裁剪出一个局部窗口。一个小的注意力模块会在这个窗口内进行精细匹配，将匹配位置优化到亚像素（Sub-pixel）精度 28。

### **C. LoFTR的优势（为何选择它）**

LoFTR的主要优势在于其Transformer提供的全局感受野（Global Receptive Field）24。这使得它能够在传统检测器（如SIFT）束手无策的挑战性区域中产生高质量的匹配：

* **低纹理区域**（如白墙、天空）  
* **运动模糊**  
* **重复图案** 4

这些特性使得LoFTR成为一个极其鲁棒的特征匹配前端。

### **D. 输出与集成：连接几何的桥梁**

LoFTR模型的输出（例如，通过HuggingFace的 pipeline 25）是一个包含 $N$ 个高置信度对应点的列表：$M \= \\{ (\\mathbf{x}\_i, \\mathbf{x}'\_i), \\text{score}\_i \\}\_{i=1...N}$。其中，每个 $\\mathbf{x} \= \[u, v\]$ 是其对应图像中的像素坐标。

LoFTR的输出虽然经过了分数阈值的过滤（例如 threshold=0.9 25），但绝非完美，它仍然会包含一定比例的**外点（Outliers）**（即错误的匹配）。同时，其半稠密的特性 5 意味着我们拥有海量的匹配数据（$N$ 通常非常大，可达数千个）。

这引导我们得出算法设计上的一个关键结论：

1. LoFTR提供了大量的（$N$ 个）匹配点 25。  
2. 这些点中混杂着一定比例的外点。  
3. 而几何估计算法（无论是5点还是8点）都是*最小解算器*（Minimal Solvers），它们对**外点极其敏感** 21。理论上，一个错误的外点就足以使整个 $E$ 或 $F$ 矩阵的估计完全失效。  
4. 因此，一个**鲁棒的估计框架是必不可少的**。我们不能简单地将所有 $N$ 个点都代入线性方程组。  
5. \*\*RANSAC（RANdom SAmple Consensus，随机样本一致性）\*\*算法 6 正是为此类场景设计的：它专门处理包含大量数据点和高比例外点的情况。  
6. LoFTR的稠密输出（24）反过来又极大地增强了RANSAC的性能：RANSAC通过“假设-验证”的模式工作，而稠密的匹配点为“验证”步骤（即统计“内点”数量）提供了坚实的数据基础，使得内点统计更加稳定和可靠。

**结论**：LoFTR的大规模、半稠密（但有噪声）的输出流，与RANSAC的鲁棒估计框架形成了完美的互补关系。

## **III. 组件二：位姿推导的几何管线**

本节详细阐述从LoFTR输出的匹配点中估计几何矩阵（$E$ 或 $F$）的两条主要路径。

### **A. 路径A：已校准方案（推荐方案）**

* **目标**：直接估计**本质矩阵 $E$**。  
* **前提**：摄像机内参矩阵 $K$ 已知。

步骤 1：坐标归一化  
对于LoFTR输出的每一对匹配点 $(\\mathbf{x}, \\mathbf{x}')$（其中 $\\mathbf{x} \= \[u, v, 1\]^T, \\mathbf{x}' \= \[u', v', 1\]^T$ 是齐次像素坐标），必须首先将其转换为归一化图像坐标：

$$\\mathbf{\\hat{x}} \= K^{-1}\\mathbf{x} \\quad \\text{且} \\quad \\mathbf{\\hat{x}}' \= K^{-1}\\mathbf{x}'$$

这一步至关重要，它移除了摄像机的投影畸变，将坐标投影到一个“理想”的成像平面上，该平面上主点位于 $(0,0)$ 且焦距为1 11。本质矩阵 $E$ 只对这些归一化坐标 $\\mathbf{\\hat{x}}$ 有效 11。  
**步骤 2：在RANSAC框架内使用5点算法鲁棒地估计 $E$**

* **为什么是5点算法？** 如前所述，$E$ 矩阵只有5个自由度 11。5点算法是求解 $E$ 的**最小解算器**（Minimal Solver）2。这意味着它仅需5对匹配点就能计算出 $E$ 的候选解（通常最多10个实数解）23。  
* **为什么最小解算器在RANSAC中表现最好？** RANSAC的效率在很大程度上取决于“随机采样”步骤。假设外点（outlier）的比例为 $\\epsilon$，我们一次采样 $k$ 个点，那么抽到一组“纯净”（不含任何外点）样本的概率是 $P\_{\\text{pure}} \= (1 \- \\epsilon)^k$。  
  * 对于5点算法 ($k=5$)：如果 $\\epsilon \= 50\\%$, $P\_{\\text{pure}} \= (0.5)^5 \= 3.125\\%$。  
  * 对于8点算法 ($k=8$)：如果 $\\epsilon \= 50\\%$, $P\_{\\text{pure}} \= (0.5)^8 \= 0.39\\%$。  
  * 在这种情况下，5点算法抽到纯净样本的概率是8点算法的8倍。这意味着它需要更少的迭代次数就能找到一个好的模型，使得RANSAC**更快、更鲁棒** 31。  
* **RANSAC流程** 6：  
  1. **循环**：迭代 $M$ 次。  
  2. **采样**：从LoFTR输出的归一化坐标 $\\{ (\\mathbf{\\hat{x}}\_i, \\mathbf{\\hat{x}}'\_i) \\}$ 中随机抽取5对点。  
  3. **求解**：运行Nistér的5点算法 23，解出所有可能的 $E\_j$ 候选矩阵（1到10个）。  
  4. **评分**：对于每一个 $E\_j$，遍历*所有*的LoFTR匹配点，计算其几何误差（例如，对称对极距离 $d(\\mathbf{\\hat{x}}'\_i, l\_i) \+ d(\\mathbf{\\hat{x}}\_i, l'\_i)$）。统计误差小于阈值 $\\tau$ 的点（即“内点”，Inliers）的数量。  
  5. **跟踪**：保留迄今为止获得最多内点支持的 $E\_{\\text{best}}$。  
  6. **结束**：$M$ 次迭代后，得到 $E\_{\\text{best}}$。  
  7. **（可选）提炼**：使用 $E\_{\\text{best}}$ 对应的*所有*内点，重新计算一个更精确的 $E$。  
* **实现**：在OpenCV中，cv::findEssentialMat 函数 9 封装了整个流程。它内部实现了RANSAC（method=cv.RANSAC）和Nistér的5点解算器 9。  
  * **输入**：points1\_norm, points2\_norm（已归一化的点）。  
  * **注意**：由于点已经归一化，调用时需设置 cameraMatrix=I（单位矩阵），或更简单地设置 focal=1.0 和 pp=(0.0, 0.0) 10。

### **B. 路径B：未校准方案（替代方案）**

* **目标**：估计**基础矩阵 $F$**。  
* **前提**：$K$ 未知或选择不使用。

**步骤 1：使用“归一化的8点算法”鲁棒地估计 $F$**

* **为什么是8点？** $F$ 有7个自由度，但最简单的*线性*解法需要8对点 7。  
* **关键：归一化是必须的！** 朴素的8点算法对像素坐标系中的噪声极其敏感，数值上非常不稳定 36。Hartley (1997) 证明，必须首先对像素坐标进行归一化（平移和缩放），这与 $K$ 矩阵的归一化是*不同*的概念 35。  
* **Hartley归一化步骤** 35：  
  1. 分别对两组点集计算质心（均值）。  
  2. 平移点集，使质心位于 $(0,0)$。  
  3. 缩放点集，使它们到原点的平均距离等于 $\\sqrt{2}$。  
  4. 此过程产生两个变换矩阵 $T\_1, T\_2$，以及归一化后的点 $\\mathbf{\\bar{x}}\_i \= T\_1 \\mathbf{x}\_i, \\mathbf{\\bar{x}}'\_i \= T\_2 \\mathbf{x}'\_i$。  
* **8点算法（线性解法）** 35：  
  1. 对于每一对归一化点 $(\\mathbf{\\bar{x}}, \\mathbf{\\bar{x}}')$，根据约束 $\\mathbf{\\bar{x}}'^T \\bar{F} \\mathbf{\\bar{x}} \= 0$ 构造 $A$ 矩阵的一行。该行为 $\[u'u, u'v, u', v'u, v'v, v', u, v, 1\]$。  
  2. 至少堆叠8个点对（来自8个LoFTR匹配）的行，构成矩阵 $A$。  
  3. 我们需求解齐次线性方程组 $A\\mathbf{f} \= 0$，其中 $\\mathbf{f}$ 是 $\\bar{F}$ 矩阵元素展开的9维向量。  
  4. 使用\*\*奇异值分解（SVD）\*\*求解。解 $\\mathbf{f}$ 对应于 $A$ 的*最小*奇异值所对应的右奇异向量（即 $A=UDV^T$ 中 $V$ 的最后一列）35。  
  5. 将9维向量 $\\mathbf{f}$ 重塑为 $3 \\times 3$ 矩阵 $\\bar{F}\_{\\text{est}}$。

**步骤 2：强制施加秩-2（Rank-2）约束**

* 由于噪声，$F$ 的定义要求其秩为2（$\\det(F)=0$）。线性解出的 $\\bar{F}\_{\\text{est}}$ 几乎总是满秩（秩为3）35。  
* 必须强制降秩：  
  1. 对 $\\bar{F}\_{\\text{est}}$ 进行SVD分解：$\\bar{F}\_{\\text{est}} \= U \\Sigma V^T$，其中 $\\Sigma \= \\text{diag}(\\sigma\_1, \\sigma\_2, \\sigma\_3)$。  
  2. 通过将最小奇异值设为0来强制约束：$\\Sigma' \= \\text{diag}(\\sigma\_1, \\sigma\_2, 0)$。  
  3. 重新计算矩阵：$\\bar{F} \= U \\Sigma' V^T$ 35。

**步骤 3：反归一化**

* 将 $\\bar{F}$ 变换回原始像素坐标系：$F \= T\_2^T \\bar{F} T\_1$ 35。

**步骤 4：从 $F$ 恢复 $E$**

* 如果在执行完上述步骤后，我们又得知了 $K$，我们可以通过 $E \= K^T F K$ 来恢复 $E$ 8。  
* 这个（LoFTR $\\rightarrow$ F $\\rightarrow$ E）的路径，显然比路径A（LoFTR $\\rightarrow$ E）更迂回，且在计算过程中引入了不必要的数值误差 39。

**实现**：OpenCV的 cv::findFundamentalMat 30 实现了上述流程，可配合 method=cv.FM\_RANSAC 或 cv.FM\_8POINT 30 使用。RANSAC版本会在鲁棒循环中执行8点算法。

### **C. 路径对比与推荐**

为了清晰地说明为何路径A是满足用户需求的最佳选择，下表总结了两条路径的关键区别：

**表 1：几何估计路径对比**

| 特性 | 路径A：已校准（推荐） | 路径B：未校准（替代方案） |
| :---- | :---- | :---- |
| **主要目标** | 估计 **本质矩阵 ($E$)** | 估计 **基础矩阵 ($F$)** |
| **必需输入** | LoFTR匹配点, **已知的 $K$** 9 | LoFTR匹配点 30 |
| **坐标空间** | 归一化坐标 ($\\mathbf{\\hat{x}} \= K^{-1}\\mathbf{x}$) 11 | 像素坐标 (内部使用Hartley归一化) \[11, 35\] |
| **最小解算器** | **5点算法** 2 | **8点算法** \[35, 36\] |
| **自由度 (DoF)** | **5** (3旋转, 2平移) 11 | **7** 11 |
| **RANSAC鲁棒性** | **极高** (所需采样点 $k=5$ 更少) 31 | 较高 (但因 $k=8$ 弱于5点法) |
| **输出** | $E$, 可*直接*恢复**度量位姿 $R, t$** (有尺度模糊) | $F$, 只能恢复*射影*几何 12 |
| **到位姿 $(R, t)$ 的路径** | E \= findEssentialMat() $\\rightarrow$ recoverPose(E) | F \= findFundamentalMat() $\\rightarrow$ E \= K^T F K $\\rightarrow$ recoverPose(E) \[17\] |
| **复杂度** | 更简单，更直接 | 更复杂，更迂回 39 |

**结论**：对于求解“位姿”($R, t$)这一明确目标，路径A（已校准）在理论上更合理，在算法上更鲁棒，在实现上也更直接。

## **IV. 组件三：从本质矩阵到候选位姿**

通过路径A的RANSAC流程，我们得到了一个鲁棒的本质矩阵 $E\_{\\text{RANSAC}}$。下一步是从 $E$ 中分解出 $R$ 和 $\\mathbf{t}$。

### **A. 强制施加 $E$ 的数学约束**

**定理**：一个 $3 \\times 3$ 矩阵 $E$ 是一个有效的本质矩阵，当且仅当它的奇异值（SVD）形式为 $(\\sigma, \\sigma, 0)$，其中 $\\sigma \> 0$ 35。

然而，从RANSAC和有噪声的LoFTR数据中估计出的 $E\_{\\text{RANSAC}}$ 不会严格满足此条件。它的奇异值 $\\Sigma$ 会近似为 $\\text{diag}(\\sigma\_1, \\sigma\_2, \\sigma\_3)$，其中 $\\sigma\_1 \\approx \\sigma\_2 \> \\sigma\_3 \> 0$ 42。

因此，在分解之前，必须将 $E\_{\\text{RANSAC}}$ “投影”到有效的本质矩阵空间：

1. 对 $E\_{\\text{RANSAC}}$ 进行SVD分解：$E\_{\\text{RANSAC}} \= U \\Sigma V^T$ 44。  
2. 创建一个“理想”的奇异值矩阵，通常做法是取前两个奇异值的平均值并置零第三个，或者（由于 $E$ 具有尺度不变性）直接使用 $\\Sigma' \= \\text{diag}(1, 1, 0)$ 35。  
3. 重新计算“干净”的 $E \= U \\Sigma' V^T$。这是在数学上最接近 $E\_{\\text{RANSAC}}$ 且满足奇异值约束的矩阵。

### **B. 推导四重几何歧义性**

从 $E \= \[\\mathbf{t}\]\_\\times R$ 求解 $R$ 和 $\\mathbf{t}$ 的过程在数学上并不是唯一的。它会产生**四种可能的解** 32。

根据Hartley & Zisserman的经典SVD分解方法 42：

* 给定“干净”的 $E \= U \\text{diag}(1, 1, 0\) V^T$。  
* 平移向量 $\\mathbf{t}$ (或其反对称矩阵 $\[\\mathbf{t}\]\_\\times$) 和旋转矩阵 $R$ 可以通过 $U$ 和 $V$ 构造出来。  
* 我们定义一个特殊的旋转矩阵 $W$（绕Z轴旋转90度）：

  $$W \= \\begin{pmatrix} 0 & \-1 & 0 \\\\ 1 & 0 & 0 \\\\ 0 & 0 & 1 \\end{pmatrix}$$  
* **四组候选解**：这四组 $(R, \\mathbf{t})$ 解是 32：  
  1. **解 1:** $\\mathbf{t} \= \\mathbf{u}\_3$ ( $U$ 的最后一列), $R \= U W V^T$  
  2. **解 2:** $\\mathbf{t} \= \-\\mathbf{u}\_3$ (反向平移), $R \= U W V^T$  
  3. **解 3:** $\\mathbf{t} \= \\mathbf{u}\_3$, $R \= U W^T V^T$  
  4. **解 4:** $\\mathbf{t} \= \-\\mathbf{u}\_3$, $R \= U W^T V^T$

这四种解在数学上都完全满足 $E \= \[\\mathbf{t}\]\_\\times R$。它们对应四种可能的物理配置 32，只有一种是正确的 42。这种歧义性源于基线（$t$ 或 $-t$）和“扭曲对”（Twisted Pair，由 $R$ 产生）的组合。

## **V. 组件四：通过“手性校验”解决歧义**

### **A. 问题：选择唯一有效的位姿**

我们必须从四个数学上可能的解中，选出那个在物理上唯一正确的解。  
手性约束（Cheirality Constraint）：这是一个简单的物理事实。如果一个3D空间点 $X$ 在两个摄像机中都被观测到，那么它必须位于两个摄像机的前方 6。  
在摄像机坐标系中，成像平面通常定义在 $Z=f$ 处，“前方”意味着该点的深度坐标 $Z$ 必须为正值，即 $Z \> 0$ 30。

### **B. 解决方案：三角测量 (Triangulation)**

为了检查3D点的深度 $Z$，我们必须首先通过**三角测量**来重建这个3D点。

三角测量是指：已知一个点的两个2D投影（$\\mathbf{x}\_1, \\mathbf{x}\_2$）和两个摄像机的投影矩阵（$P\_1, P\_2$），求解该点的3D空间位置 $X$ 6。

我们将使用RANSAC步骤中找到的内点（Inliers）集（即LoFTR找到的、且与 $E$ 一致的匹配点）来进行手性校验。

### **C. 三角测量算法：直接线性变换 (DLT)**

DLT（Direct Linear Transform）是解决三角测量问题的一种标准线性方法 53。

**DLT数学推导** 52：

1. **摄像机矩阵**：  
   * 摄像机1（置于世界坐标系原点）：$P\_1 \= K \[I | \\mathbf{0}\]$。  
   * 摄像机2（根据候选解 $j$）：$P\_2 \= K$。  
2. **投影方程**：$\\mathbf{x} \\sim P \\mathbf{X}$，其中 $\\mathbf{X}$ 是 $4 \\times 1$ 齐次3D坐标，$\\mathbf{x}$ 是 $3 \\times 1$ 齐次2D坐标。  
3. 该方程等价于叉乘为零：$\\mathbf{x} \\times (P \\mathbf{X}) \= 0$。  
4. 设 $\\mathbf{x} \= \[x, y, 1\]^T$，$P$ 的三行分别为 $\\mathbf{p}\_1^T, \\mathbf{p}\_2^T, \\mathbf{p}\_3^T$。叉乘展开后，我们可以得到两个关于 $\\mathbf{X}$ 的线性方程（第三个方程是前两个的线性组合）：  
   * $x(\\mathbf{p}\_3^T \\mathbf{X}) \- (\\mathbf{p}\_1^T \\mathbf{X}) \= 0 \\implies (x \\mathbf{p}\_3^T \- \\mathbf{p}\_1^T) \\mathbf{X} \= 0$  
   * $y(\\mathbf{p}\_3^T \\mathbf{X}) \- (\\mathbf{p}\_2^T \\mathbf{X}) \= 0 \\implies (y \\mathbf{p}\_3^T \- \\mathbf{p}\_2^T) \\mathbf{X} \= 0$  
5. 对于两个视图（$\\mathbf{x}\_1$ from $P\_1$, $\\mathbf{x}\_2$ from $P\_2$），我们总共得到 $2+2=4$ 个线性方程。我们将它们堆叠成一个 $4 \\times 4$ 的矩阵 $A$：  
   $$ A \= \\begin{pmatrix} (x\_1 \\mathbf{p}{1,3}^T \- \\mathbf{p}{1,1}^T) \\ (y\_1 \\mathbf{p}{1,3}^T \- \\mathbf{p}{1,2}^T) \\ (x\_2 \\mathbf{p}{2,3}^T \- \\mathbf{p}{2,1}^T) \\ (y\_2 \\mathbf{p}{2,3}^T \- \\mathbf{p}{2,2}^T) \\end{pmatrix} $$  
6. 求解齐次方程 $A \\mathbf{X} \= 0$。与8点算法类似，解 $\\mathbf{X}$ 是 $A$ 的SVD分解中，对应最小奇异值的右奇异向量（$V$ 的最后一列）52。  
7. 将齐次解 $\\mathbf{X} \=^T$ 转换为非齐次3D坐标：$\\mathbf{X}\_{\\text{3D}} \=^T$。

### **D. 完整的手性校验算法**

1. **输入**：  
   * 四组位姿候选解 $\\{ (R\_j, \\mathbf{t}\_j) \\}\_{j=1...4}$。  
   * RANSAC的内点集（Inlier Set）$\\{ (\\mathbf{x}\_i, \\mathbf{x}'\_i) \\}$ (注意：这里使用**像素坐标**，因为 $K$ 包含在 $P$ 矩阵中)。  
   * 内参矩阵 $K$。  
2. **设置 $P\_1 \= K \[I | \\mathbf{0}\]$** （摄像机1固定在原点）。  
3. 初始化得分计数器 scores \= 。  
4. **For $j \= 1$ to 4**（遍历每个候选解）：  
5. 设置 $P\_2 \= K$。  
6. **For $i \= 1$ to $N$**（遍历每个内点匹配）：  
7. 使用DLT算法（V.C节），通过 $(\\mathbf{x}\_i, \\mathbf{x}'\_i)$ 和 $(P\_1, P\_2)$ 三角测量出3D点 $\\mathbf{X}\_i$。  
8. 获取 $\\mathbf{X}\_i$ 在摄像机1坐标系下的非齐次坐标 $\\mathbf{X}\_{\\text{3D}, 1}$。  
9. **检查深度 1**：如果 $\\mathbf{X}\_{\\text{3D}, 1}$ 的 $Z$ 坐标 $\> 0$（在摄像机1前方）。  
10. **检查深度 2**：将该点变换到摄像机2的坐标系：$\\mathbf{X}\_{\\text{3D}, 2} \= R\_j \\cdot \\mathbf{X}\_{\\text{3D}, 1} \+ \\mathbf{t}\_j$。  
11. 如果 $\\mathbf{X}\_{\\text{3D}, 2}$ 的 $Z$ 坐标 $\> 0$（在摄像机2前方）。  
12. **计数**：如果**两个深度都为正**，则 scores\[j\]++。  
13. **寻找胜者**：具有最高 scores 的候选解 $j$ 即为物理上正确的解。  
14. **输出**：$R \= R\_{\\text{winner}}$, $\\mathbf{t} \= \\mathbf{t}\_{\\text{winner}}$。

**实现**：OpenCV的 cv::recoverPose 函数 14 完美地封装了\*\*第四节（分解）**和**第五节（手性校验）\*\*的全部内容 30。它接受 $E$ 矩阵和RANSAC的内点作为输入，自动执行SVD分解、测试4种假说、运行手性校验，并最终只返回唯一的、正确的 $R, \\mathbf{t}$ 30。

## **VI. 综合：从LoFTR到位姿的完整算法**

本节将所有组件合成为一个完整的、可执行的算法流程。

### **A. 前提条件**

1. 两幅输入图像 $I\_1, I\_2$。  
2. 一个预训练的LoFTR模型（例如HuggingFace上的 zju-community/efficientloftr 25）。  
3. 摄像机内参矩阵 $K$（假设两幅图像使用同一摄像机拍摄，因此 $K$ 相同 8）。

### **B. 算法伪代码（基于OpenCV）**

Python

import cv2  
import numpy as np  
from transformers import pipeline

\# \--- 输入 \---  
\# img1, img2: 图像文件路径  
\# K: 3x3 的摄像机内参矩阵 (numpy array)

\# \--- 组件一：LoFTR 特征匹配 (第二节) \---  
\# 初始化 LoFTR 模型 (使用HuggingFace Transformers示例 )  
keypoint\_matcher \= pipeline(task="keypoint-matching",   
                            model="zju-community/efficientloftr")

\# 运行 LoFTR 推理  
\# results 包含一个字典列表，每个字典含有一对匹配点   
\# (假设已安装HuggingFace的 'transformers' 和 'timm' 库)  
\# (为简化, 此处假设 img1, img2 是已加载的图像对象)  
\# results \= keypoint\_matcher(\[img1\_path, img2\_path\], threshold=0.9)

\# (为使伪代码可独立运行，此处使用占位符数据)  
\# 实际使用中，请替换为上一行注释掉的真实LoFTR输出  
\# pts1\_pixel \= np.array(\[m\['keypoint\_image\_0'\] for m in results\])  
\# pts2\_pixel \= np.array(\[m\['keypoint\_image\_1'\] for m in results\])

\# \--- 占位符数据 (仅为演示) \---  
\# K \= np.array(\[, , \], dtype=float)  
\# pts1\_pixel \= np.random.rand(100, 2\) \* 1000  
\# pts2\_pixel \= pts1\_pixel \+ np.random.rand(100, 2\) \* 5  
\# \--- 占位符结束 \---

\# \--- 组件二：几何管线 (第三节, 路径A) \---

\# 步骤 A.1: 坐标归一化 (K逆乘)  
\# OpenCV的 \`undistortPoints\` 可用于此目的 (假设无畸变)  
\# 输入格式需为 (N, 1, 2\)  
if 'pts1\_pixel' not in locals():  
    print("错误：请使用真实的LoFTR模型填充 'pts1\_pixel' 和 'pts2\_pixel'")  
    \# 在实际应用中此处应抛出异常  
    exit()

pts1\_norm \= cv2.undistortPoints(pts1\_pixel.reshape(-1, 1, 2), K, None)  
pts2\_norm \= cv2.undistortPoints(pts2\_pixel.reshape(-1, 1, 2), K, None)  
\# \[21, 39\]

\# 步骤 A.2: 使用5点法和RANSAC鲁棒地估计E  
\# 因为点已归一化, 我们设置 focal=1.0, pp=(0,0) \[10\]  
\#   
E, mask\_E \= cv2.findEssentialMat(pts1\_norm, pts2\_norm,   
                                 focal=1.0, pp=(0.0, 0.0),   
                                 method=cv2.RANSAC,   
                                 prob=0.999, threshold=1.0)

\# \--- 组件三 & 四：矩阵分解与手性校验 (第四、五节) \---  
\# \`cv.recoverPose\` 自动执行 SVD 分解、  
\# 测试4种候选解  并执行手性校验 \[30, 50\]  
\# 来寻找唯一的正确位姿   
\# 它需要相同的归一化点作为输入  
\# \[14, 59\]  
inlier\_count, R, t, mask\_pose \= cv2.recoverPose(E,   
                                               pts1\_norm,   
                                               pts2\_norm,   
                                               mask=mask\_E)

\# \--- 输出 \---  
\# R: 3x3 旋转矩阵  
\# t: 3x1 平移向量 (单位向量, 见第七节)

print("相对旋转矩阵 (R):\\n", R)  
print("相对平移向量 (t) (单位向量):\\n", t)  
print(f"找到 {inlier\_count} 个通过手性校验的有效点（位于两个相机前方）。")

\# return R, t

## **VII. 关键局限性与结论**

### **A. 不可避免的尺度模糊性**

基于单目摄像机（monocular）的纯两视图几何算法，存在一个固有的、无法在数学上解决的局限性：**尺度模糊**（Scale Ambiguity）10。

**数学推导**：

1. 整个算法基于对极约束：$\\mathbf{\\hat{x}}'^T E \\mathbf{\\hat{x}} \= 0$ 15。  
2. 本质矩阵的定义为：$E \= \[\\mathbf{t}\]\_\\times R$ 19。  
3. 假设 $(R, \\mathbf{t})$ 是一组有效解。  
4. 现在考虑一个新的平移向量 $\\mathbf{t}' \= s \\cdot \\mathbf{t}$，其中 $s \\neq 0$ 是任意标量。  
5. 新的本质矩阵 $E' \= \[\\mathbf{t}'\]\_\\times R \= \[s \\cdot \\mathbf{t}\]\_\\times R \= s \\cdot (\[\\mathbf{t}\]\_\\times R) \= s \\cdot E$。  
6. 将 $E'$ 代入对极约束：$\\mathbf{\\hat{x}}'^T (s \\cdot E) \\mathbf{\\hat{x}} \= s \\cdot (\\mathbf{\\hat{x}}'^T E \\mathbf{\\hat{x}}) \= s \\cdot 0 \= 0$。

**结论**：约束方程对任意缩放因子 $s$ 都成立。这意味着算法无法区分摄像机是平移了1厘米还是100米 61。

实际后果：  
cv::recoverPose 函数返回的平移向量 $\\mathbf{t}$ 是一个单位向量（Unit Vector），即其模长 $| \\mathbf{t} | \= 1$ 10。它只能告诉我们摄像机运动的方向，而不能告诉我们运动的距离。

### **B. 如何恢复真实尺度**

要获得具有真实物理尺度（Metric Scale）的位姿，本算法必须辅以额外的信息 64：

1. **已知的3D信息**：如果在场景中，LoFTR匹配的两个点之间的真实物理距离是已知的（例如，一个A4纸的边长）。  
2. **已知的基线**：如果 $I\_1$ 和 $I\_2$ 来自一个预先校准好的双目相机（Stereo Rig），那么两个摄像机光心之间的物理距离 $| \\mathbf{t} |$ 是已知的。  
3. **辅助传感器**：使用IMU（惯性测量单元）2 或RGB-D摄像机（可提供深度）65。  
4. **多视图SfM**：引入第三张、第四张图像... 在一个多视图的重建流程中，尺度可以通过多视图之间的约束一致性来确定。

### **C. 最终建议：优化**

本报告设计的算法（LoFTR \+ RANSAC(5点) \+ recoverPose）提供了一个**鲁棒的位姿估计**。然而，这个解是基于RANSAC的最小集假设和内点投票得出的，并非“最优”解。

为了获得最高的精度，推荐将此算法的输出 $(R, \\mathbf{t})$ 以及通过DLT三角化得到的内点3D坐标 $\\mathbf{X}\_i$ 51，作为**Bundle Adjustment (BA，光束法平差)算法的初始值** 6。

BA是一种非线性优化技术，它会同时微调所有的摄像机位姿 $(R, \\mathbf{t})$ 和所有3D点 $\\mathbf{X}\_i$ 的位置，其目标是最小化**重投影误差**（Reprojection Error）—— 即观测到的2D点（来自LoFTR）与重建的3D点投影回图像上的2D点之间的总距离。这将产生一个在统计意义上最优的重建结果。

#### **引用的著作**

1. Relative pose estimation for multiple cameras using Lie algebra optimization, 访问时间为 十一月 1, 2025， [https://opg.optica.org/abstract.cfm?uri=ao-58-11-2963](https://opg.optica.org/abstract.cfm?uri=ao-58-11-2963)  
2. Minimal Solutions to Relative Pose Estimation From Two Views Sharing a Common Direction With Unknown Focal Length, 访问时间为 十一月 1, 2025， [https://openaccess.thecvf.com/content\_CVPR\_2020/papers/Ding\_Minimal\_Solutions\_to\_Relative\_Pose\_Estimation\_From\_Two\_Views\_Sharing\_CVPR\_2020\_paper.pdf](https://openaccess.thecvf.com/content_CVPR_2020/papers/Ding_Minimal_Solutions_to_Relative_Pose_Estimation_From_Two_Views_Sharing_CVPR_2020_paper.pdf)  
3. SRPose: Two-view Relative Pose Estimation with Sparse Keypoints \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/html/2407.08199v1](https://arxiv.org/html/2407.08199v1)  
4. LoFTR: Detector-Free Local Feature Matching With Transformers \- CVF Open Access, 访问时间为 十一月 1, 2025， [https://openaccess.thecvf.com/content/CVPR2021/papers/Sun\_LoFTR\_Detector-Free\_Local\_Feature\_Matching\_With\_Transformers\_CVPR\_2021\_paper.pdf](https://openaccess.thecvf.com/content/CVPR2021/papers/Sun_LoFTR_Detector-Free_Local_Feature_Matching_With_Transformers_CVPR_2021_paper.pdf)  
5. Efficient LoFTR: Semi-Dense Local Feature Matching with Sparse-Like Speed \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/html/2403.04765v2](https://arxiv.org/html/2403.04765v2)  
6. Structure from Motion \- CMSC426 Computer Vision, 访问时间为 十一月 1, 2025， [https://cmsc426.github.io/sfm/](https://cmsc426.github.io/sfm/)  
7. Epipolar Geometry \- OpenCV, 访问时间为 十一月 1, 2025， [https://docs.opencv.org/4.x/da/de9/tutorial\_py\_epipolar\_geometry.html](https://docs.opencv.org/4.x/da/de9/tutorial_py_epipolar_geometry.html)  
8. Essential Matrix from Fundamental Matrix in OpenCV \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/23943602/essential-matrix-from-fundamental-matrix-in-opencv](https://stackoverflow.com/questions/23943602/essential-matrix-from-fundamental-matrix-in-opencv)  
9. cv.findEssentialMat \- mexopencv, 访问时间为 十一月 1, 2025， [https://amroamroamro.github.io/mexopencv/matlab/cv.findEssentialMat.html](https://amroamroamro.github.io/mexopencv/matlab/cv.findEssentialMat.html)  
10. Usage of findEssentialMat function in OpenCV 3.0 \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/32283365/usage-of-findessentialmat-function-in-opencv-3-0](https://stackoverflow.com/questions/32283365/usage-of-findessentialmat-function-in-opencv-3-0)  
11. What is the difference between the fundamental matrix and the essential matrix? \- Computer Science Stack Exchange, 访问时间为 十一月 1, 2025， [https://cs.stackexchange.com/questions/41327/what-is-the-difference-between-the-fundamental-matrix-and-the-essential-matrix](https://cs.stackexchange.com/questions/41327/what-is-the-difference-between-the-fundamental-matrix-and-the-essential-matrix)  
12. 基于轨迹基的三维非刚体射影重建方法, 访问时间为 十一月 1, 2025， [https://xk.sia.cn/cn/article/doi/10.13976/j.cnki.xk.2017.0198](https://xk.sia.cn/cn/article/doi/10.13976/j.cnki.xk.2017.0198)  
13. 基于射影重建的线性摄像机自标定方法 \- 软件学报, 访问时间为 十一月 1, 2025， [https://jos.org.cn/jos/article/abstract/20021211?st=article\_issue](https://jos.org.cn/jos/article/abstract/20021211?st=article_issue)  
14. Determine the relative camera pose given two RGB camera frames in openCV-python, 访问时间为 十一月 1, 2025， [https://robotics.stackexchange.com/questions/14456/determine-the-relative-camera-pose-given-two-rgb-camera-frames-in-opencv-python](https://robotics.stackexchange.com/questions/14456/determine-the-relative-camera-pose-given-two-rgb-camera-frames-in-opencv-python)  
15. Essential and fundamental matrices, 访问时间为 十一月 1, 2025， [https://cecas.clemson.edu/\~stb/projective/node20.html](https://cecas.clemson.edu/~stb/projective/node20.html)  
16. Epipolar Geometry and the Fundamental Matrix \- Purdue Engineering, 访问时间为 十一月 1, 2025， [https://engineering.purdue.edu/kak/computervision/ECE661Folder/Lecture23.pdf](https://engineering.purdue.edu/kak/computervision/ECE661Folder/Lecture23.pdf)  
17. Getting the essential from the fundamental matrix \- Computer Science Stack Exchange, 访问时间为 十一月 1, 2025， [https://cs.stackexchange.com/questions/44862/getting-the-essential-from-the-fundamental-matrix](https://cs.stackexchange.com/questions/44862/getting-the-essential-from-the-fundamental-matrix)  
18. Fundamental matrix (computer vision) \- Wikipedia, 访问时间为 十一月 1, 2025， [https://en.wikipedia.org/wiki/Fundamental\_matrix\_(computer\_vision)](https://en.wikipedia.org/wiki/Fundamental_matrix_\(computer_vision\))  
19. Computer Vision: What is the difference between the essential matrix and the fundamental matrix? \- Quora, 访问时间为 十一月 1, 2025， [https://www.quora.com/Computer-Vision-What-is-the-difference-between-the-essential-matrix-and-the-fundamental-matrix](https://www.quora.com/Computer-Vision-What-is-the-difference-between-the-essential-matrix-and-the-fundamental-matrix)  
20. Generalized Essential Matrix: Properties of the Singular Value Decomposition, 访问时间为 十一月 1, 2025， [https://people.kth.se/\~miraldo/pub/2014imavis.pdf](https://people.kth.se/~miraldo/pub/2014imavis.pdf)  
21. OpenCV findFundamentalMat very unstable and sensitive \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/25251676/opencv-findfundamentalmat-very-unstable-and-sensitive](https://stackoverflow.com/questions/25251676/opencv-findfundamentalmat-very-unstable-and-sensitive)  
22. About 8-point and 5-point algorithm : r/computervision \- Reddit, 访问时间为 十一月 1, 2025， [https://www.reddit.com/r/computervision/comments/cr8jgw/about\_8point\_and\_5point\_algorithm/](https://www.reddit.com/r/computervision/comments/cr8jgw/about_8point_and_5point_algorithm/)  
23. An Efficient Solution to the Five-Point Relative Pose Problem Abstract 1\. Introduction, 访问时间为 十一月 1, 2025， [https://www-users.cse.umn.edu/\~hspark/CSci5980/nister.pdf](https://www-users.cse.umn.edu/~hspark/CSci5980/nister.pdf)  
24. LoFTR: Detector-Free Local Feature Matching with Transformers, 访问时间为 十一月 1, 2025， [https://zju3dv.github.io/loftr/](https://zju3dv.github.io/loftr/)  
25. EfficientLoFTR \- Hugging Face, 访问时间为 十一月 1, 2025， [https://huggingface.co/docs/transformers/en/model\_doc/efficientloftr](https://huggingface.co/docs/transformers/en/model_doc/efficientloftr)  
26. Efficient LoFTR: Semi-Dense Local Feature Matching with Sparse-Like Speed \- CVF Open Access, 访问时间为 十一月 1, 2025， [https://openaccess.thecvf.com/content/CVPR2024/papers/Wang\_Efficient\_LoFTR\_Semi-Dense\_Local\_Feature\_Matching\_with\_Sparse-Like\_Speed\_CVPR\_2024\_paper.pdf](https://openaccess.thecvf.com/content/CVPR2024/papers/Wang_Efficient_LoFTR_Semi-Dense_Local_Feature_Matching_with_Sparse-Like_Speed_CVPR_2024_paper.pdf)  
27. \[2202.00770\] Local Feature Matching with Transformers for low-end devices \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/abs/2202.00770](https://arxiv.org/abs/2202.00770)  
28. Local Feature Matching with Transformers (LoFTR) \- GeeksforGeeks, 访问时间为 十一月 1, 2025， [https://www.geeksforgeeks.org/computer-vision/local-feature-matching-with-transformers-loftr/](https://www.geeksforgeeks.org/computer-vision/local-feature-matching-with-transformers-loftr/)  
29. Learning to Produce Semi-dense Correspondences for Visual Localization \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/html/2402.08359v1](https://arxiv.org/html/2402.08359v1)  
30. Camera Calibration and 3D Reconstruction \- OpenCV Documentation, 访问时间为 十一月 1, 2025， [https://docs.opencv.org/4.x/d9/d0c/group\_\_calib3d.html](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)  
31. Five-Point Motion Estimation Made Easy \- The Australian National University, 访问时间为 十一月 1, 2025， [https://users.cecs.anu.edu.au/\~hongdong/new5pt\_cameraREady\_ver\_1.pdf](https://users.cecs.anu.edu.au/~hongdong/new5pt_cameraREady_ver_1.pdf)  
32. Direct Solutions for Computing Fundamental and Essential Matrix, 访问时间为 十一月 1, 2025， [https://www.ipb.uni-bonn.de/html/teaching/photo12-2021/2021-pho2-04-fe-direct.pptx.pdf](https://www.ipb.uni-bonn.de/html/teaching/photo12-2021/2021-pho2-04-fe-direct.pptx.pdf)  
33. Fast Iterative Five point Relative Pose Estimation \- DiVA portal, 访问时间为 十一月 1, 2025， [https://www.diva-portal.org/smash/get/diva2:612068/FULLTEXT02](https://www.diva-portal.org/smash/get/diva2:612068/FULLTEXT02)  
34. How to use five-point.cpp edit \- OpenCV Q\&A Forum, 访问时间为 十一月 1, 2025， [https://answers.opencv.org/question/17584/how-to-use-five-pointcpp/](https://answers.opencv.org/question/17584/how-to-use-five-pointcpp/)  
35. Eight-point algorithm \- Wikipedia, 访问时间为 十一月 1, 2025， [https://en.wikipedia.org/wiki/Eight-point\_algorithm](https://en.wikipedia.org/wiki/Eight-point_algorithm)  
36. In defence of the 8-point algorithm, 访问时间为 十一月 1, 2025， [https://users.cecs.anu.edu.au/\~hartley/Papers/fundamental/fundamental.pdf](https://users.cecs.anu.edu.au/~hartley/Papers/fundamental/fundamental.pdf)  
37. 8 Point Algorithm Essential and Fundamental Matrices, 访问时间为 十一月 1, 2025， [http://ece631web.groups.et.byu.net/Lectures/ECEn631%2013%20-%208%20Point%20Algorithm.pdf](http://ece631web.groups.et.byu.net/Lectures/ECEn631%2013%20-%208%20Point%20Algorithm.pdf)  
38. 12.4 8-Point Algorithm \- Carnegie Mellon University, 访问时间为 十一月 1, 2025， [https://www.cs.cmu.edu/\~16385/s17/Slides/12.4\_8Point\_Algorithm.pdf](https://www.cs.cmu.edu/~16385/s17/Slides/12.4_8Point_Algorithm.pdf)  
39. Extracting the Essential matrix from the Fundamental matrix edit \- OpenCV Q\&A Forum, 访问时间为 十一月 1, 2025， [https://answers.opencv.org/question/209787/extracting-the-essential-matrix-from-the-fundamental-matrix/](https://answers.opencv.org/question/209787/extracting-the-essential-matrix-from-the-fundamental-matrix/)  
40. cv.findFundamentalMat \- mexopencv, 访问时间为 十一月 1, 2025， [http://amroamroamro.github.io/mexopencv/matlab/cv.findFundamentalMat.html](http://amroamroamro.github.io/mexopencv/matlab/cv.findFundamentalMat.html)  
41. Compute fundamental matrix with 8 point algorithm \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/57757484/compute-fundamental-matrix-with-8-point-algorithm](https://stackoverflow.com/questions/57757484/compute-fundamental-matrix-with-8-point-algorithm)  
42. Essential matrix \- Wikipedia, 访问时间为 十一月 1, 2025， [https://en.wikipedia.org/wiki/Essential\_matrix](https://en.wikipedia.org/wiki/Essential_matrix)  
43. Reconstruction from two calibrated views 0.1 The epipolar constraint \- GMU CS Department, 访问时间为 十一月 1, 2025， [https://cs.gmu.edu/\~kosecka/it835/lect4.pdf](https://cs.gmu.edu/~kosecka/it835/lect4.pdf)  
44. Singular value decomposition \- Wikipedia, 访问时间为 十一月 1, 2025， [https://en.wikipedia.org/wiki/Singular\_value\_decomposition](https://en.wikipedia.org/wiki/Singular_value_decomposition)  
45. SVD of Essential Matrix : r/computervision \- Reddit, 访问时间为 十一月 1, 2025， [https://www.reddit.com/r/computervision/comments/wc0ev8/svd\_of\_essential\_matrix/](https://www.reddit.com/r/computervision/comments/wc0ev8/svd_of_essential_matrix/)  
46. Four solutions to the decomposition of the essential matrix. (a)... | Download Scientific Diagram \- ResearchGate, 访问时间为 十一月 1, 2025， [https://www.researchgate.net/figure/Four-solutions-to-the-decomposition-of-the-essential-matrix-a-Rotation-matrix-R1-and\_fig3\_385399550](https://www.researchgate.net/figure/Four-solutions-to-the-decomposition-of-the-essential-matrix-a-Rotation-matrix-R1-and_fig3_385399550)  
47. 3D Computer Vision \- CMP, 访问时间为 十一月 1, 2025， [https://cmp.felk.cvut.cz/cmp/courses/TDV/2012W/lectures/tdv-2012-06.pdf](https://cmp.felk.cvut.cz/cmp/courses/TDV/2012W/lectures/tdv-2012-06.pdf)  
48. Decomposition of Essential Matrix: Validation of the four possible solutions for R and T, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/22807039/decomposition-of-essential-matrix-validation-of-the-four-possible-solutions-for](https://stackoverflow.com/questions/22807039/decomposition-of-essential-matrix-validation-of-the-four-possible-solutions-for)  
49. kornia.geometry.epipolar \- Read the Docs, 访问时间为 十一月 1, 2025， [https://kornia.readthedocs.io/en/latest/geometry.epipolar.html](https://kornia.readthedocs.io/en/latest/geometry.epipolar.html)  
50. OpenCV: What does it mean when the number of inliers returned by recoverPose() function is 0? \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/74029853/opencv-what-does-it-mean-when-the-number-of-inliers-returned-by-recoverpose-f](https://stackoverflow.com/questions/74029853/opencv-what-does-it-mean-when-the-number-of-inliers-returned-by-recoverpose-f)  
51. The optimal triangulation method is not really optimal \- ResearchGate, 访问时间为 十一月 1, 2025， [https://www.researchgate.net/publication/370952197\_The\_optimal\_triangulation\_method\_is\_not\_really\_optimal](https://www.researchgate.net/publication/370952197_The_optimal_triangulation_method_is_not_really_optimal)  
52. 11.4 Triangulation \- Carnegie Mellon University, 访问时间为 十一月 1, 2025， [https://www.cs.cmu.edu/\~16385/s17/Slides/11.4\_Triangulation.pdf](https://www.cs.cmu.edu/~16385/s17/Slides/11.4_Triangulation.pdf)  
53. Triangulation, 访问时间为 十一月 1, 2025， [https://users.cecs.anu.edu.au/\~hartley/Papers/triangulation/triangulation.pdf](https://users.cecs.anu.edu.au/~hartley/Papers/triangulation/triangulation.pdf)  
54. Direct Linear Transforms (DLT) \- Temuge Batpurev, 访问时间为 十一月 1, 2025， [https://temugeb.github.io/computer\_vision/2021/02/06/direct-linear-transorms.html](https://temugeb.github.io/computer_vision/2021/02/06/direct-linear-transorms.html)  
55. 3D Reconstruction Using the Direct Linear Transform \- Daniel Bardsley, 访问时间为 十一月 1, 2025， [http://bardsley.org.uk/wp-content/uploads/2007/02/3d-reconstruction-using-the-direct-linear-transform.pdf](http://bardsley.org.uk/wp-content/uploads/2007/02/3d-reconstruction-using-the-direct-linear-transform.pdf)  
56. Direct linear transformation \- Wikipedia, 访问时间为 十一月 1, 2025， [https://en.wikipedia.org/wiki/Direct\_linear\_transformation](https://en.wikipedia.org/wiki/Direct_linear_transformation)  
57. Absolute Triangulation Algorithms for Space Exploration | Journal of Guidance, Control, and Dynamics \- Aerospace Research Central, 访问时间为 十一月 1, 2025， [https://arc.aiaa.org/doi/10.2514/1.G006989](https://arc.aiaa.org/doi/10.2514/1.G006989)  
58. Lecture 03 Camera Calibration \- UZH, 访问时间为 十一月 1, 2025， [https://rpg.ifi.uzh.ch/docs/teaching/2022/03\_camera\_calibration.pdf](https://rpg.ifi.uzh.ch/docs/teaching/2022/03_camera_calibration.pdf)  
59. cv.recoverPose \- mexopencv, 访问时间为 十一月 1, 2025， [https://amroamroamro.github.io/mexopencv/matlab/cv.recoverPose.html](https://amroamroamro.github.io/mexopencv/matlab/cv.recoverPose.html)  
60. Understanding cv2.recoverPose's coordinate frame transformations \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/77522308/understanding-cv2-recoverposes-coordinate-frame-transformations](https://stackoverflow.com/questions/77522308/understanding-cv2-recoverposes-coordinate-frame-transformations)  
61. given an image(maybe name it im1) with unknown camera pose, and its sibling image with known camera pose, how to get the camera pose of im1? \- Stack Overflow, 访问时间为 十一月 1, 2025， [https://stackoverflow.com/questions/77709769/given-an-imagemaybe-name-it-im1-with-unknown-camera-pose-and-its-sibling-imag](https://stackoverflow.com/questions/77709769/given-an-imagemaybe-name-it-im1-with-unknown-camera-pose-and-its-sibling-imag)  
62. Self-Supervised Relative Pose With Homography Model-Fitting in the Loop \- CVF Open Access, 访问时间为 十一月 1, 2025， [https://openaccess.thecvf.com/content/WACV2023/papers/Muller\_Self-Supervised\_Relative\_Pose\_With\_Homography\_Model-Fitting\_in\_the\_Loop\_WACV\_2023\_paper.pdf](https://openaccess.thecvf.com/content/WACV2023/papers/Muller_Self-Supervised_Relative_Pose_With_Homography_Model-Fitting_in_the_Loop_WACV_2023_paper.pdf)  
63. Relative Pose Estimation through Affine Corrections of Monocular Depth Priors \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/html/2501.05446v1](https://arxiv.org/html/2501.05446v1)  
64. Globally Optimal Relative Pose and Scale Estimation from Only Image Correspondences with Known Vertical Direction \- MDPI, 访问时间为 十一月 1, 2025， [https://www.mdpi.com/2220-9964/13/7/246](https://www.mdpi.com/2220-9964/13/7/246)  
65. Dissecting scale from pose estimation in visual odometry \- Computer Vision @ LEMS, 访问时间为 十一月 1, 2025， [https://vision2.lems.brown.edu/graduateStudents/hongyi/BMVC2017.pdf](https://vision2.lems.brown.edu/graduateStudents/hongyi/BMVC2017.pdf)  
66. RSA: Resolving Scale Ambiguities in Monocular Depth Estimators through Language Descriptions \- arXiv, 访问时间为 十一月 1, 2025， [https://arxiv.org/html/2410.02924v1](https://arxiv.org/html/2410.02924v1)