
The derived controller requires that we know the values of $q_r$, $\dot{q} _r$ and $\ddot{q} _r$ and $s$. This in turn requires the generation of $q_d$, $\dot{q} _d$ and $\ddot{q} _d$, because these values are computed from the equations:

$$
\begin{aligned}
e &= q - q_d \\
\dot{e} &= \dot{q} - \dot{q}_d \\
s &= \dot{e} + \lambda e \\
\dot{q}_r &= \dot{q}_d - \lambda e \\
\ddot{q}_r &= \ddot{q}_d - \lambda \dot{e} \\
\end{aligned} 
$$

During simulation, without filtering the reference setpoint, the solver stopped prematurely, probably caused by a derivative state being close to infinity. In order to solve this, we enforce that all of the signals are smooth. This can be done by generating $q_d$ and then sending them through the filter:  

$$\frac{k^3}{\left(s+k\right)^3}, \quad k \in \mathbb{R}^+
$$ 
  
This way, $q_d$, $\dot{q} _d$ and $\ddot{q} _d$, and the variables above derived from it, won't exhibit sudden jumps. This was first implemented as a simple input-output transfer function. The problem then being that we needed to differentiate the filtered output again. And also the transfer function block doens't allow for specification of initial conditions. The implementation can be seen below:

<img width="933" height="409" alt="bilde" src="https://github.com/user-attachments/assets/1819ee92-6208-4037-9621-51a75acdb6a5" />  

Another approach was just simply writing up the state space formulation manually. It is then:  

$$
\begin{aligned}
x &=
\begin{bmatrix}
y \\ \dot y \\ \ddot y
\end{bmatrix}^{T},
&
\dot x &= A x + B u,
&
y &= C x,
\\
A &=
\begin{bmatrix}
0 & 1 & 0 \\
0 & 0 & 1 \\
-k^3 & -3k^2 & -3k
\end{bmatrix},
&
B &=
\begin{bmatrix}
0 \\ 0 \\ k^3
\end{bmatrix}^{T},
&
C &= I_3,
\quad
D = 0
\end{aligned}
$$

In simulink it looks like:

<img width="1120" height="445" alt="bilde" src="https://github.com/user-attachments/assets/ca792146-e7ce-4c75-b1a1-c3ad21260f92" />