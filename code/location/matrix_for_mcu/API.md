# matrix_for_mcu -- API 函数接口表

> 所有 API 位于 `namespace matrix`，用户通过 `#include "matrix_for_mcu.hpp"` 引入。

---

## 目录

- [1. 通用约定](#1-通用约定)
- [2. Matrix\<T,M,N\> -- 通用矩阵](#2-matrixtmn--通用矩阵)
- [3. Vector\<T,M\> -- 列向量](#3-vectortm--列向量)
- [4. Vector3\<T\> -- 三维向量](#4-vector3t--三维向量)
- [5. Scalar\<T\> -- 标量封装](#5-scalart--标量封装)
- [6. SquareMatrix\<T,M\> -- 方阵](#6-squarematrixtm--方阵)
- [7. Slice\<T,P,Q,M,N\> -- 零拷贝子矩阵](#7-slicetpqmn--零拷贝子矩阵)
- [8. Euler\<T\> -- 欧拉角](#8-eulert--欧拉角)
- [9. Dcm\<T\> -- 方向余弦矩阵](#9-dcmt--方向余弦矩阵)
- [10. Quaternion\<T\> -- 四元数](#10-quaterniont--四元数)
- [11. 数学工具函数（自由函数）](#11-数学工具函数自由函数)
- [12. C API（cpp2c_api.h）](#12-c-apicpp2c_apih)
- [13. 类型别名速查表](#13-类型别名速查表)

---

## 1. 通用约定

| 约定 | 说明 |
|------|------|
| 模板参数 `T` | 浮点类型，通常为 `float` 或 `double` |
| 模板参数 `M` | 行数（编译期常量） |
| 模板参数 `N` | 列数（编译期常量） |
| 存储布局 | **行优先** 1D 数组：`element(i,j)` -> `_data[i * N + j]` |
| 内存分配 | 全部栈分配（`T _data[M * N]`），零堆使用 |
| 索引基准 | 全部 0-based |
| 默认容差 | `1e-5` (float) / `1e-10` (double) |
| 命名空间 | `matrix` |

---

## 2. Matrix\<T,M,N\> -- 通用矩阵

**文件：** `Matrix.hpp`
**继承链：** 基类（无父类）

### 2.1 构造函数

| 签名 | 说明 |
|------|------|
| `Matrix()` | 默认构造，全部元素零初始化 |
| `Matrix(const T data_[M*N])` | 从 1D 行优先数组构造（memcpy） |
| `Matrix(const T data_[M][N])` | 从 2D 数组构造 |
| `Matrix(const Matrix<T,M,N>& other)` | 拷贝构造（memcpy） |
| `Matrix(const Slice<T,M,N,P,Q>& in_slice)` | 从 Slice 拷贝构造 |

### 2.2 元素访问

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator()(size_t i, size_t j)` | `T&` | 可读写元素访问 |
| `operator()(size_t i, size_t j) const` | `const T&` | 只读元素访问 |
| `data()` | `T*` | 返回原始数据指针（连续内存） |
| `data() const` | `const T*` | 只读原始数据指针 |
| `row(size_t i)` | `T*` | 第 i 行首地址 |
| `row(size_t i) const` | `const T*` | 第 i 行只读首地址 |

### 2.3 静态属性

| 签名 | 返回 | 说明 |
|------|------|------|
| `rows()` | `constexpr size_t` | 行数 M |
| `cols()` | `constexpr size_t` | 列数 N |

### 2.4 初始化

| 签名 | 返回 | 说明 |
|------|------|------|
| `setZero()` | `void` | 全部清零（memset） |
| `setAll(T val)` | `void` | 全部填充为 val |
| `setIdentity()` | `void` | 对角置 1，其余置 0 |
| `identity()` | `Matrix<T,M,N>` (static) | 静态工厂：返回单位矩阵 |
| `zeros()` | `Matrix<T,M,N>` (static) | 静态工厂：返回零矩阵 |

### 2.5 赋值

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator=(const Matrix<T,M,N>& other)` | `Matrix<T,M,N>&` | 深拷贝（memcpy，自赋值安全） |

### 2.6 矩阵算术（同尺寸）

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator+(const Matrix<T,M,N>&)` | `Matrix<T,M,N>` | 矩阵加法 |
| `operator-(const Matrix<T,M,N>&)` | `Matrix<T,M,N>` | 矩阵减法 |
| `operator-()` | `Matrix<T,M,N>` | 一元取负 |
| `operator+=(const Matrix<T,M,N>&)` | `void` | 原地加法 |
| `operator-=(const Matrix<T,M,N>&)` | `void` | 原地减法 |

### 2.7 矩阵乘法

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator*(const Matrix<T,N,P>&) const` | `Matrix<T,M,P>` | (MxN) x (NxP) -> (MxP) |
| `operator*=(const Matrix<T,N,P>&)` | `void` | 原地乘法（要求 P==N） |

### 2.8 逐元素运算（Hadamard）

| 签名 | 返回 | 说明 |
|------|------|------|
| `emult(const Matrix<T,M,N>&) const` | `Matrix<T,M,N>` | 逐元素乘法 |
| `edivide(const Matrix<T,M,N>&) const` | `Matrix<T,M,N>` | 逐元素除法 |

### 2.9 标量运算

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator+(T scalar) const` | `Matrix<T,M,N>` | 矩阵 + 标量 |
| `operator-(T scalar) const` | `Matrix<T,M,N>` | 矩阵 - 标量 |
| `operator*(T scalar) const` | `Matrix<T,M,N>` | 矩阵 x 标量 |
| `operator/(T scalar) const` | `Matrix<T,M,N>` | 矩阵 / 标量 |
| `operator+=(T scalar)` | `void` | 原地加标量 |
| `operator-=(T scalar)` | `void` | 原地减标量 |
| `operator*=(T scalar)` | `void` | 原地乘标量 |
| `operator/=(T scalar)` | `void` | 原地除标量 |

### 2.10 矩阵属性

| 签名 | 返回 | 说明 |
|------|------|------|
| `norm() const` | `T` | Frobenius 范数 |
| `norm_squared() const` | `T` | 范数平方（避免 sqrt） |
| `transpose() const` | `Matrix<T,N,M>` | 转置 |
| `T() const` | `Matrix<T,N,M>` | 转置别名 |

### 2.11 比较

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator==(const Matrix<T,M,N>&) const` | `bool` | 逐元素相等（容差 1e-5） |
| `operator!=(const Matrix<T,M,N>&) const` | `bool` | 逐元素不等 |
| `isEqual(const Matrix& a, const Matrix& b, T eps)` | `bool` (static) | 带自定义容差比较 |

### 2.12 行列操作

| 签名 | 返回 | 说明 |
|------|------|------|
| `swapRows(size_t r1, size_t r2)` | `void` | 交换两行 |
| `swapCols(size_t c1, size_t c2)` | `void` | 交换两列 |

### 2.13 子矩阵视图

| 签名 | 返回 | 说明 |
|------|------|------|
| `slice<P,Q>(size_t row, size_t col)` | `Slice<T,P,Q,M,N>` | 提取 PxQ 零拷贝子矩阵 |
| `slice<P,Q>(size_t row, size_t col) const` | `const Slice<T,P,Q,M,N>` | 只读零拷贝子矩阵 |

### 2.14 数据导出

| 签名 | 返回 | 说明 |
|------|------|------|
| `copyTo(T dst[M*N]) const` | `void` | 行优先拷贝到 1D 数组（memcpy） |
| `copyToColumnMajor(T dst[M*N]) const` | `void` | 列优先拷贝到 1D 数组 |

### 2.15 调试

| 签名 | 返回 | 说明 |
|------|------|------|
| `write_string(char* buf, size_t n) const` | `void` | 格式化写入用户缓冲区 |
| `print() const` | `void` | printf 打印（栈缓冲 <=1024 字节） |

### 2.16 非成员函数

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator*(T scalar, const Matrix<T,M,N>& m)` | `Matrix<T,M,N>` | 标量 x 矩阵（交换律） |

---

## 3. Vector\<T,M\> -- 列向量

**文件：** `Vector.hpp`
**继承：** `Matrix<T, M, 1>`

### 3.1 构造函数

| 签名 | 说明 |
|------|------|
| `Vector()` | 默认构造，Mx1 零向量 |
| `Vector(const T data_[M])` | 从 M 元素数组构造 |
| `Vector(const Matrix<T,M,1>& other)` | 从 Mx1 矩阵隐式转换 |
| `Vector(const Vector<T,M>& other)` | 拷贝构造 |
| （继承自 Matrix 的其他构造函数） | |

### 3.2 元素访问

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator()(size_t i)` | `T&` | 单索引元素访问 |
| `operator()(size_t i) const` | `const T&` | 只读单索引访问 |

### 3.3 赋值

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator=(const Matrix<T,M,1>&)` | `Vector<T,M>&` | 从 Mx1 矩阵赋值 |
| `operator=(const Vector<T,M>&)` | `Vector<T,M>&` | 拷贝赋值 |

### 3.4 向量运算

| 签名 | 返回 | 说明 |
|------|------|------|
| `dot(const Vector<T,M>& other) const` | `T` | 点积（内积） |
| `norm() const` | `T` | 欧几里得范数 |
| `norm_squared() const` | `T` | 范数平方 |
| `length() const` | `T` | 同 norm() |
| `length_squared() const` | `T` | 同 norm_squared() |
| `unit() const` | `Vector<T,M>` | 返回单位向量（不修改自身，零向量返回零向量） |
| `normalize()` | `void` | 原地归一化（零向量无操作） |

---

## 4. Vector3\<T\> -- 三维向量

**文件：** `Vector3.hpp`
**继承：** `Vector<T, 3>`

### 4.1 构造函数

| 签名 | 说明 |
|------|------|
| `Vector3()` | 默认构造，(0,0,0) |
| `Vector3(T x, T y, T z)` | 三个标量分量 |
| `Vector3(const T data_[3])` | 从 3 元素数组构造 |
| `Vector3(const Vector<T,3>& other)` | 从 Vector 拷贝 |
| `Vector3(const Matrix<T,3,1>& other)` | 从 3x1 矩阵隐式转换 |

### 4.2 3D 向量专属运算

| 签名 | 返回 | 说明 |
|------|------|------|
| `cross(const Vector3<T>& other) const` | `Vector3<T>` | 叉积 **a** x **b** |
| `operator%(const Vector3<T>& other) const` | `Vector3<T>` | 叉积运算符别名（PX4 兼容） |
| `hat() const` | `SquareMatrix<T,3>` | 反对称矩阵 [v]x，满足 [v]x.**w** = **v**x**w** |
| `skew() const` | `SquareMatrix<T,3>` | hat() 别名 |
| `vee(const SquareMatrix<T,3>& S)` | `Vector3<T>` (static) | 从反对称矩阵提取向量（hat 的逆） |

### 4.3 便利类型别名

| 别名 | 完整类型 |
|------|---------|
| `Vector3f` | `Vector3<float>` |
| `Vector3d` | `Vector3<double>` |

---

## 5. Scalar\<T\> -- 标量封装

**文件：** `Scalar.hpp`
**继承：** `Matrix<T, 1, 1>`

### 5.1 构造函数与赋值

| 签名 | 说明 |
|------|------|
| `Scalar()` | 默认构造，值为 0 |
| `Scalar(T val)` | 从原始类型构造 |
| `Scalar(const Matrix<T,1,1>& other)` | 从 1x1 矩阵构造 |
| `operator T() const` | 隐式转换为 T |
| `operator=(T val)` | 从原始类型赋值 |

### 5.2 访问器

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator()()` | `T&` | 零参数读写访问 |
| `operator()() const` | `const T&` | 零参数只读访问 |

---

## 6. SquareMatrix\<T,M\> -- 方阵

**文件：** `SquareMatrix.hpp`
**继承：** `Matrix<T, M, M>`

### 6.1 构造函数

| 签名 | 说明 |
|------|------|
| `SquareMatrix()` | 默认构造，MxM 零矩阵 |
| `SquareMatrix(const Matrix<T,M,M>& other)` | 从 MxM 矩阵隐式转换 |
| （继承自 Matrix 的其他构造函数） | |

### 6.2 静态工厂

| 签名 | 返回 | 说明 |
|------|------|------|
| `identity()` | `SquareMatrix<T,M>` (static) | 返回单位矩阵 |

### 6.3 方阵专属运算

| 签名 | 返回 | 说明 |
|------|------|------|
| `I() const` | `SquareMatrix<T,M>` | 返回逆矩阵 |
| `I(SquareMatrix<T,M>& out) const` | `void` | 逆矩阵写入 out（避免拷贝） |
| `trace() const` | `T` | 迹（对角线元素和） |
| `diag() const` | `Vector<T,M>` | 提取对角线为列向量 |
| `uncorrelateCovariance()` | `void` | 非对角线置零（EKF 协方差辅助） |

### 6.4 逆矩阵算法（自动派发）

| 尺寸 | 算法 |
|:----:|------|
| 1x1 | `1/a` |
| 2x2 | 闭式解 `(1/det) * [[d,-b],[-c,a]]` |
| 3x3 | 余子式展开（adjugate / det） |
| >=4x4 | Gauss-Jordan 全选主元消元（栈上限 M<=10） |

### 6.5 便利类型别名

| 别名 | 完整类型 |
|------|---------|
| `SquareMatrix2f` / `SquareMatrix2d` | `SquareMatrix<float/double, 2>` |
| `SquareMatrix3f` / `SquareMatrix3d` | `SquareMatrix<float/double, 3>` |
| `SquareMatrix4f` / `SquareMatrix4d` | `SquareMatrix<float/double, 4>` |
| `SquareMatrix6f` / `SquareMatrix6d` | `SquareMatrix<float/double, 6>` |

---

## 7. Slice\<T,P,Q,M,N\> -- 零拷贝子矩阵

**文件：** `Slice.hpp`
**继承：** 独立类（不继承 Matrix）

> PxQ 窗口视图，指向 MxN 的后备矩阵。**不持有数据** -- 仅存储指针 + 行步长。
> !! 必须在后备矩阵生命周期内使用，禁止跨函数返回。

### 7.1 构造函数

| 签名 | 说明 |
|------|------|
| `Slice(Matrix<T,M,N>& backing, size_t row, size_t col)` | 从可读写 Matrix 构造 |
| `Slice(const Matrix<T,M,N>& backing, size_t row, size_t col)` | 从只读 Matrix 构造 |

### 7.2 元素访问

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator()(size_t i, size_t j)` | `T&` | 可读写（写穿到后备矩阵） |
| `operator()(size_t i, size_t j) const` | `const T&` | 只读 |

### 7.3 赋值（写穿）

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator=(const Matrix<T,P,Q>& other)` | `Slice&` | 从 Matrix 整体赋值（写穿） |
| `operator=(const Slice<T,P,Q,MM,NN>& other)` | `Slice&` | 从另一个 Slice 赋值（写穿） |

---

## 8. Euler\<T\> -- 欧拉角

**文件：** `Euler.hpp`
**继承：** `Vector<T, 3>`
**约定：** Body 3-2-1 (Z-Y-X) Tait-Bryan

| 索引 | 希腊字母 | 英文名 | 含义 |
|:----:|:--------:|--------|------|
| 0 | phi (phi) | roll | 绕 X 轴旋转 |
| 1 | th (theta) | pitch | 绕 Y 轴旋转 |
| 2 | psi (psi) | yaw | 绕 Z 轴旋转 |

### 8.1 构造函数

| 签名 | 说明 |
|------|------|
| `Euler()` | 默认构造，(0,0,0) |
| `Euler(T roll, T pitch, T yaw)` | 三个角度分量 |
| `Euler(const Vector<T,3>& other)` | 从 Vector<3> 构造 |

### 8.2 命名访问器

| 签名 (读写) | 签名 (只读) | 说明 |
|:-----------|:-----------|------|
| `phi()` | `phi() const` | phi = roll |
| `theta()` | `theta() const` | th = pitch |
| `psi()` | `psi() const` | psi = yaw |
| `roll()` | `roll() const` | 同 phi() |
| `pitch()` | `pitch() const` | 同 theta() |
| `yaw()` | `yaw() const` | 同 psi() |

### 8.3 便利类型别名

| 别名 | 完整类型 |
|------|---------|
| `Eulerf` | `Euler<float>` |
| `Eulerd` | `Euler<double>` |

---

## 9. Dcm\<T\> -- 方向余弦矩阵

**文件：** `Dcm.hpp`
**继承：** `SquareMatrix<T, 3>`
**默认构造：** 单位矩阵（无旋转）

### 9.1 构造函数

| 签名 | 说明 |
|------|------|
| `Dcm()` | 默认：单位矩阵 |
| `Dcm(const SquareMatrix<T,3>& m)` | 从 3x3 方阵转换 |
| `Dcm(const Matrix<T,3,3>& m)` | 从 3x3 矩阵转换 |

### 9.2 欧拉角转换

| 签名 | 返回 | 说明 |
|------|------|------|
| `from_euler(const Euler<T>& euler)` | `Dcm<T>` (static) | 欧拉角 -> DCM（Body 3-2-1） |
| `to_euler() const` | `Euler<T>` | DCM -> 欧拉角（含万向节锁处理） |

### 9.3 四元数转换

| 签名 | 返回 | 说明 |
|------|------|------|
| `from_quaternion(const Quaternion<T>& q)` | `Dcm<T>` (static) | 四元数 -> DCM |
| `to_quaternion() const` | `Quaternion<T>` | DCM -> 四元数 |

### 9.4 向量旋转

| 签名 | 返回 | 说明 |
|------|------|------|
| `rotate(const Vector3<T>& v) const` | `Vector3<T>` | **v'** = **R** . **v** |
| `operator*(const Vector3<T>& v) const` | `Vector3<T>` | rotate() 运算符形式 |

### 9.5 重正交化

| 签名 | 返回 | 说明 |
|------|------|------|
| `reorthogonalize()` | `void` | Gram-Schmidt 对称修正数值漂移 |

### 9.6 便利类型别名

| 别名 | 完整类型 |
|------|---------|
| `Dcmf` | `Dcm<float>` |
| `Dcmd` | `Dcm<double>` |

---

## 10. Quaternion\<T\> -- 四元数

**文件：** `Quaternion.hpp`
**继承：** `Vector<T, 4>`
**约定：** Hamilton 表示 q = (w, x, y, z)，单位四元数 (1,0,0,0) 表示无旋转

### 10.1 构造函数

| 签名 | 说明 |
|------|------|
| `Quaternion()` | 默认：单位四元数 (1,0,0,0) |
| `Quaternion(T w, T x, T y, T z)` | 四个分量 |
| `Quaternion(const T data_[4])` | 从 4 元素数组构造 |
| `Quaternion(const Vector<T,4>& other)` | 从 Vector<4> 构造 |
| `Quaternion(const Quaternion<T>& other)` | 拷贝构造 |
| `Quaternion(const Dcm<T>& R)` | 从 DCM 构造 |
| `Quaternion(const Euler<T>& euler)` | 从欧拉角构造 |
| `Quaternion(const Vector3<T>& src, const Vector3<T>& dst)` | 两向量间最短旋转 |

### 10.2 分量访问

| 签名 (读写) | 签名 (只读) | 分量 |
|:-----------|:-----------|:----:|
| `w()` | `w() const` | 标量部分 |
| `x()` | `x() const` | 向量 x |
| `y()` | `y() const` | 向量 y |
| `z()` | `z() const` | 向量 z |

### 10.3 四元数代数

| 签名 | 返回 | 说明 |
|------|------|------|
| `operator*(const Quaternion<T>& q) const` | `Quaternion<T>` | Hamilton 乘法（组合旋转） |
| `operator*=(const Quaternion<T>& q)` | `void` | 原地 Hamilton 乘法 |
| `conjugate() const` | `Quaternion<T>` | 共轭 (w, -x, -y, -z) |
| `inverse() const` | `Quaternion<T>` | 逆（单位四元数等同共轭） |
| `inversed() const` | `Quaternion<T>` | 逆的别名（PX4 兼容） |
| `invert()` | `void` | 原地取逆 |
| `canonicalize()` | `void` | 确保 w >= 0（q 与 -q 等价） |

### 10.4 向量旋转

| 签名 | 返回 | 说明 |
|------|------|------|
| `rotate_vector(const Vector3<T>& v) const` | `Vector3<T>` | **v'** = q.**v**.q^-^1（高效直接公式，不经过 DCM） |
| `conjugate(const Vector3<T>& v) const` | `Vector3<T>` | rotate_vector 别名（PX4 兼容） |
| `conjugate_inversed(const Vector3<T>& v) const` | `Vector3<T>` | 逆旋转：**v** = q^-^1.**v'**.q |

### 10.5 运动学导数

| 签名 | 返回 | 说明 |
|------|------|------|
| `derivative(const Vector3<T>& omega) const` | `Quaternion<T>` | dq/dt = 1/2.q.[0,**w**]，**w** 为**机体**系角速度 |
| `derivative1(const Vector3<T>& omega) const` | `Quaternion<T>` | derivative 别名（PX4 兼容） |
| `derivative2(const Vector3<T>& omega) const` | `Quaternion<T>` | dq/dt = 1/2.[0,**w**].q，**w** 为**世界**系角速度 |

### 10.6 姿态转换

| 签名 | 返回 | 说明 |
|------|------|------|
| `to_dcm() const` | `Dcm<T>` | -> 旋转矩阵 |
| `to_dcm(const Quaternion& q, Dcm& R)` | `void` (static) | 四元数 -> DCM（写入已有对象） |
| `to_euler() const` | `Euler<T>` | -> 欧拉角 |
| `to_axis_angle(Vector3<T>& axis, T& angle) const` | `void` | -> 转轴（归一化）+ 转角 [rad] |

### 10.7 静态工厂

| 签名 | 返回 | 说明 |
|------|------|------|
| `from_dcm(Quaternion& q, const Dcm& R)` | `void` (static) | DCM -> 四元数（写入已有对象） |
| `from_euler(Quaternion& q, const Euler& e)` | `void` (static) | 欧拉角 -> 四元数（写入已有对象） |
| `from_axis_angle(const Vector3<T>& axis, T angle)` | `Quaternion<T>` (static) | 转轴 + 转角 -> 四元数 |

### 10.8 便利类型别名

| 别名 | 完整类型 |
|------|---------|
| `Quatf` | `Quaternion<float>` |
| `Quatd` | `Quaternion<double>` |

---

## 11. 数学工具函数（自由函数）

**文件：** `math.hpp`
**位置：** `namespace matrix`

### 11.1 常量

| 常量 | float 版 | double 版 | 值 |
|------|:--------:|:---------:|----|
| pi | `PI_F` | `PI_D` | 3.14159265... |
| pi/2 | `PI_2_F` | `PI_2_D` | 1.57079633... |
| pi/4 | `PI_4_F` | `PI_4_D` | 0.78539816... |
| 2pi | `TWO_PI_F` | `TWO_PI_D` | 6.28318531... |
| pi/180 | `PI_DIV_180_F` | `PI_DIV_180_D` | 0.01745329... |
| 180/pi | `_180_DIV_PI_F` | `_180_DIV_PI_D` | 57.29577951... |

### 11.2 角度包裹

| 签名 | 返回 | 说明 |
|------|------|------|
| `wrap_pi(T angle)` | `T` | 包裹到 [-pi, pi) |
| `wrap_2pi(T angle)` | `T` | 包裹到 [0, 2pi) |
| `wrap_180(T angle)` | `T` | 包裹到 [-180, 180) 度 |
| `wrap_360(T angle)` | `T` | 包裹到 [0, 360) 度 |

### 11.3 浮点比较

| 签名 | 返回 | 说明 |
|------|------|------|
| `isEqualF(T a, T b, T eps)` | `bool` | 自定义容差比较 |
| `isEqualF(float a, float b)` | `bool` | float 默认容差 1e-5 |
| `isEqualF(double a, double b)` | `bool` | double 默认容差 1e-10 |
| `matrixIsEqual(const T* a, const T* b, size_t n, T eps)` | `bool` | 数组逐元素比较 |

### 11.4 约束与符号

| 签名 | 返回 | 说明 |
|------|------|------|
| `constrain(T val, T lower, T upper)` | `T` | 限幅到 [lower, upper] |
| `max(T a, T b)` | `T` | 取较大值 |
| `min(T a, T b)` | `T` | 取较小值 |
| `sign(T val)` | `T` | 符号函数：+1 / -1 / 0 |
| `signNoZero(T val)` | `T` | 符号函数：+1 / -1（永不为 0） |

### 11.5 角度转换

| 签名 | 返回 | 说明 |
|------|------|------|
| `radians(T degrees)` | `T` | 度 -> 弧度 |
| `degrees(T radians)` | `T` | 弧度 -> 度 |

### 11.6 浮点分类

| 签名 | 返回 | 说明 |
|------|------|------|
| `is_finite(T val)` | `bool` | 检查是否为有限值（非 NaN 非 Inf） |

---

## 12. C API（cpp2c_api.h）

**文件：** `cpp2c_api.h` / `cpp2c_api.cpp`
**适用：** 从 C 代码（如 `Cpu0_Main.c`）调用 C++ 矩阵库

### 12.1 测试套件

| 签名 | 返回 | 说明 |
|------|------|------|
| `matrix_test_run_all(void)` | `int` | 运行全部 193 项测试，0=全部通过 |
| `matrix_test_get_passed(void)` | `int` | 最近一次测试通过数 |
| `matrix_test_get_failed(void)` | `int` | 最近一次测试失败数 |
| `matrix_test_get_total(void)` | `int` | 最近一次测试总数 |

### 12.2 快速自检

| 签名 | 返回 | 说明 |
|------|------|------|
| `matrix_quick_self_check(void)` | `int` | 4 项快速检查（矩阵乘 + 逆 + 四元数 + Euler-DCM 往返），0=通过，适合上电自检 |

---

## 13. 类型别名速查表

### 13.1 float 别名（推荐，适配 AURIX 硬件 FPU）

| 别名 | 完整类型 | 用途 |
|------|---------|------|
| `Vector3f` | `Vector3<float>` | 3D 向量 |
| `Eulerf` | `Euler<float>` | 欧拉角 |
| `Dcmf` | `Dcm<float>` | 旋转矩阵 |
| `Quatf` | `Quaternion<float>` | 四元数 |
| `SquareMatrix2f` | `SquareMatrix<float, 2>` | 2x2 方阵 |
| `SquareMatrix3f` | `SquareMatrix<float, 3>` | 3x3 方阵 |
| `SquareMatrix4f` | `SquareMatrix<float, 4>` | 4x4 方阵 |
| `SquareMatrix6f` | `SquareMatrix<float, 6>` | 6x6 方阵（EKF 协方差） |

### 13.2 double 别名

| 别名 | 完整类型 |
|------|---------|
| `Vector3d` | `Vector3<double>` |
| `Eulerd` | `Euler<double>` |
| `Dcmd` | `Dcm<double>` |
| `Quatd` | `Quaternion<double>` |
| `SquareMatrix2d` | `SquareMatrix<double, 2>` |
| `SquareMatrix3d` | `SquareMatrix<double, 3>` |
| `SquareMatrix4d` | `SquareMatrix<double, 4>` |
| `SquareMatrix6d` | `SquareMatrix<double, 6>` |

### 13.3 通用别名

| 别名 | 完整类型 |
|------|---------|
| `matrix::size_t` | `::size_t`（跨平台兼容） |

---

## 快速索引（按功能查找）

| 想做什么 | 使用 |
|---------|------|
| 矩阵乘法 | `Matrix::operator*()` |
| 求逆矩阵 | `SquareMatrix::I()` |
| 向量点积 | `Vector::dot()` |
| 向量叉积 | `Vector3::cross()` 或 `operator%()` |
| 向量归一化 | `Vector::unit()` / `Vector::normalize()` |
| 反对称矩阵 | `Vector3::hat()` / `Vector3::skew()` |
| 四元数旋转向量 | `Quaternion::rotate_vector()` |
| 欧拉角->四元数 | `Quaternion(Euler)` 构造函数 |
| 四元数->DCM | `Quaternion::to_dcm()` |
| DCM->欧拉角 | `Dcm::to_euler()` |
| 四元数运动学 | `Quaternion::derivative(omega)` |
| 角度包裹 | `wrap_pi()` / `wrap_2pi()` |
| 子矩阵视图 | `Matrix::slice<P,Q>()` |
| 协方差非对角清零 | `SquareMatrix::uncorrelateCovariance()` |
| DCM 数值漂移修正 | `Dcm::reorthogonalize()` |
| C 代码调用 | `#include "cpp2c_api.h"` |
