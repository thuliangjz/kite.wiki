# 2维风筝求解器说明

## 定常问题求解器

### 问题描述

![const](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/const.png)

受力分析如图，风筝在空中受到重力和绳子的拉力以及由于收到风的作用而产生的拉力(F_d)和升力(F_l)。其中：

![f_df_l](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/formular_fd_fl.png)

F_d和F_l与风筝面积(A)，空气密度(rho)，风相对风筝速度(V_rel)的平方以及一个由受风角度(上图中的alpha角)决定的函数（分别记为C_d和C_l）成正比关系。**在定常问题下，由于风筝不动，V_rel=V_wind**

定长问题问的是能够使得风筝受力平衡的风筝线与地面的夹角是多少（上图中的phi角）

### 算法描述

根据受力平衡以及几何约束，消去拉力最终得到：

![zero_function](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/formular_zero.png)

C_l和C_d可能是任意给定的函数（实际过程中可能是通过对采样点进行差值得到的分段线性函数），没有解析解，所以采用数值方法，通过二分法得到一个可能的phi角。

算法的实现在`const.py`中，求解算法由类`ConstantSolver`实现。在借助二分法求phi角时，首先通过一个比较小的步长对整个求解区间进行探索，找到两个异号的点，然后在这两个点之间进行二分法求解。

### 测试程序

在`test.py`中，针对几个给定的场景，对`ConstantSolver`进行了定性的单元测试，详细的测试样例可以参看`TestConstantSolverCDLL`类。

## 动态问题求解器

### 问题描述

![dynamic](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/dynamic.png)

风筝受力个数不发生改变，但是此时风筝具有速度，v_rel与v_wind不再相同。同时绳子不一定是固定的，有一个装置控制着绳子的收缩（或者释放）速度`v_control`。在给定与定常问题中相同的数据外，还给定起始时刻，风筝的位矢和速度（矢量），以及各个时刻的`v_control`，求以后一段时间内风筝的运动轨迹。

### 算法描述

在给定位矢和速度的情况下，风筝的受力只有拉力T不知道，但是由于拉力始终沿着绳子的方向，故可以使用角动量守恒消去T：

![angular_momentum](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/formular_am.png)

转化成代数式并化简：

![deriv_v_vertical](https://raw.githubusercontent.com/wiki/thuliangjz/kite/doc/formular_deriv_vv.png)

这里将风筝的速度分解为沿绳子的速度v_parallel和垂直于风筝的速度v_vertical，同时使用行列式来计算二维向量的向量积。

一旦计算出了切向速度随时间的变化率，结合v_control=v_parallel就可以得到速度矢量随时间的变化率，从而用数值方法迭代更新位矢和速度矢量。

求解器实现为`DynamicSolver`类。具体接口见设计规约。

### 测试程序

目前完成了`demo_dynamic.py`模块来通过可视化的方式检测在定常问题环境下（此时v_control=0）系统能否达到稳定，从可视化结果来看，系统能够最终在平衡点附近做小幅度震荡。平衡点的phi角和定长求解器解出的phi误差在接受范围内。

## 设计规约

### 定常问题求解器接口

+ `set_constants`：设置定长求解器的定值参数，包括风筝的质量(mass)，风筝面积(area)，空气密度(density)，风的速度(v_wind**这里是一维数据，正方向参考标准规定**)
+ `set_c_l`：设置C_l函数，传入的`c_l`是一个函数对象，这个对象应该是`utils.KiteFunction`的一个子类，在这个子类中规定了要用到的接口。已经给出了一个样例实现`SampleFunction`类，该类接受一系列采样数据，给定一个采样最大最小值之间的数据就可以根据相邻两个采样点计算插值。
+ `set_c_d`：设置C_d函数，其余同上
+ `compute`: 传入phi角，计算上面的求零点函数在phi处的值
+ `solve`：在设置完成参数之后调用该方法，给定首次探索步长比例explore_step_ratio(即探索步长/求解区间长)和最终能够接受的误差delta，返回一个满足条件的phi或者抛出错误（如果初次探索没有找到零点或者在double精度内没有满足要求精度的解）

### 动态问题求解器接口

+ `init`：系统参数以及边界条件。系统参数包括：
  + mass（风筝质量）, 

  + density（空气密度）, 

  + area（风筝面积）, 

  + c_d（drag系数随受风角度的变化函数）, 

  + c_l（lift系数随着受风角度的变化函数）, 

  + v_wind（风速，通过向量形式给出）。

  边界参数包括：

  + v_vertical_0：初始的垂直于绳子的速度（v_vertical的方向以$\vec{r}$的方向逆时针旋转90为正方向）
  + r_0：初始条件下风筝的位矢。

+ `step`　计算下一步的位置矢量以及v_vertical，基于当前步的v_vertical和计算得到的deriv_v_vertical（v_vertical的导数）

+ `get_pos`　获取当前的（计算时间，r, v_vertical）元组

+ `get_v_parallel` 一个需要后期进一步填写的接口，该函数在step中会被调用，始终返回的是当前逻辑步骤下的速度。在测试环境下，该函数可以设计为只根据当前计算到的时钟进行返回即可。在真实环境下，如果应该保证求解到的时间总是略滞后于真实时间，速度的返回不一定总是返回采样值，也可以考虑根据本次采样和上次采样的结果进行插值：如果当前计算完成时，下一个读取间隔还没有到，则阻塞到下一次采样间隔来临（或者可以考虑使用轮询，因为采样的时间间隔本来就比较短），如果已经超过了下一次采样的时间间隔（比如计算消耗了过长的时间或者系统出现了卡顿），那么采样之后返回当前的v_parallel时需要对插值的长度进行调整，**从而在初始化时设定的采样间隔是一个建议值，系统只能保证best effort**。

  为了保证DynamicSolver的实现尽量保持稳定，设计一个VReader基类，具有read方法，该方法接受一个表示当前求解时间的变量logic_time作为参数，返回该逻辑时间下的v_parallel。

### 标准规定一览

+ 定常问题
  + 风速始终保持水平方向，以水平向左为正方向。
  + phi是风筝线所在射线和水平向左的射线沿顺时针方向的夹角
  + 受风角alpha规定为规定为位矢r顺时针旋转90度得到的向量与相对风速v_rel的夹角
+ 动态问题
  + `v_parallel`的正方向与位矢r的正方向相同
  + `v_vertical`的正方向为位矢r顺时针旋转90度，这主要是考虑到通过行列式计算力和位矢的向量积时力在位矢前面。