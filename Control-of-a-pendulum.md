The goal is to control a simple pendulum through the use of adaptive control.  The equation for the pendulum is given by:  

$$ml^{2} \ddot{q} + \beta \dot{q} + mgl\sin(q)=\tau$$

, where q is the declination of the pendulum,  

$\tau$ - input torque,  

m - point mass of the pendulum,  

l - length,  

$\beta$ - damping coefficient  

g - gravitational constant  


Its difficult to apply the usual adaptive control schemes because this system is both nonlinear and of second order. If for example we had a second order system that was also linear, we could apply either an MRAC scheme or a pole placement method. If we had a nonlinear system but of first order, we could try to make the system state follow that of a linear first order system in a direct MRAC scheme. To prove stability, we would then use a lyapunov function on the form:  
 $V=\frac{1}{2}e^{2} + \frac{1}{2}\tilde{a}^{T}\Gamma^{-1}\tilde{a}$,  
,where e is the tracking error: $x-xm$  
, $\tilde{a}$ is the error in the controller coefficients  
, $\Gamma$ is the adaptive gain

Since this is a second order system we would have to introduce a positive definite term with $\dot{e}$. Lets try the naive approach and see why it doesn't work.
## Naive Approach
A controller that would stabilize the system is:  

$$u=a_{1}\ddot{q}_{d} + a_{2}\dot{q}_{d} + a_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)$$  

, where $a_{1}$, $a_{2}$ and $a_{3}$ are the coefficients of the pendulum equation.  
This input stabilizes our system because by defining the error: $e=q-q_{d}$, we get that the error dynamics is equal to:

$$a_{1}\ddot{e}+\left(\beta + K_{d} \right)\dot{e} + K_{p}e = 0$$  

Lets now assume that the controller coefficients are unknown. We define $a_{1}, a_{2}, a_{3}$ to be the real controller coefficients and $\hat a_{1} , \hat a_{2} , \hat a_{3}$ to be their respective estimates. Use the $\textit{Certainty Equivalence Principle}$ to get the controller: 

 $$u=\hat{a}_{1}\ddot{q}_{d} + \hat{a}_{2}\dot{q}_{d} + \hat{a}_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)$$  

Inserted into the dynamics:  

 $$a_{1} \ddot{q} + a_{2} \dot{q} + a_{3} \sin(q)=\hat{a}_{1}\ddot{q}_{d} + \hat{a}_{2}\dot{q}_{d} + \hat{a}_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)$$

$$
\begin{aligned}
a_{1} \ddot{q} + a_{2} \dot{q} + a_{3} \sin(q) &=\hat{a}_{1}\ddot{q}_{d} + \hat{a}_{2}\dot{q}_{d} + \hat{a}_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)  \quad | \text{add} -\left( a_1 \ddot{q}_d + a_2 \dot{q}_d \right)\\ 
a_1 \ddot{e} + \left(a_2 + K_d \right) \dot{e} + K_p e &= \tilde a_1 \ddot q_d + \tilde a_2 \dot q_d + \tilde a_3 \sin(q)  \quad | \text{where  } \tilde a = \hat a - a\\
\end{aligned}
$$

The lyapunov analysis is then:  
 
$$\begin{aligned} 
V &= \frac{1}{2} \left(a_1 \dot{e}^2 + K_p e^2 + \tilde{a}^{T}\Gamma^{-1}\tilde{a} \right) \\
\dot{V} &= -\left(a_2 + K_d \right) \dot{e}^2 \\
\end{aligned}
$$  

Through barbalats lemma, the strongest we can conclude here is that $\dot{e}$ goes to zero. This is a major reason as to why we can't use this approach.

## Industry standard approach: using a filtered tracking error

Now we base our derivation of a new variable "s"

$$ s = \dot e + \lambda e = \dot{q} - \dot{q} _r, \quad \lambda > 0 $$

The control input is now  

$$u=a_{1}\ddot{q}_{r} + a_{2}\dot{q}_{r} + a_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)$$

Inserted into the dynamics yields:

$$ a_1 \dot{s} + \left(a_2 + K_d \right)s = \left(K_d \lambda - K_p \right) e $$  

By letting $$\lambda = K_p/K_d$$, we can guarantee that s converges to zero.  

Now, let the coefficients be unknown again. If we insert the controller:  

$$u=\hat{a}_{1}\ddot{q}_{r} + \hat{a}_{2}\dot{q}_{r} + \hat{a}_{3}\sin(q) -K_{p} \left(q-q_{d}\right) -K_{d} \left( \dot{q}-\dot{q}_{d} \right)$$

Inserted into the dynamics and using a similar algebraic trick:  

$$ a_1 \dot{s} = -\left(a_2 + K_d \right)s + \tilde{a}_1 \ddot{q}_r + \tilde{a}_2 \dot{q}_r + \tilde{a}_3 \sin{q} $$ 

The lyapunov analysis is then:  

$$\begin{aligned} 
V &= \frac{1}{2} \left(a_1 s^2 + \tilde{a}^{T}\Gamma^{-1}\tilde{a} \right) \\
\dot{V} &= s a_2 \dot{s} + \tilde{a}^{T}\Gamma^{-1}\tilde{\dot{a}} \\
&= -\left(a_2 + K_d\right)s^2 + \tilde{a}^{T} \begin{bmatrix} \ddot{q}_{r} \\ \dot{q}_{r} \\ \sin{q} \end{bmatrix} ^{T} s + \tilde{a}^{T}\Gamma^{-1}\tilde{\dot{a}} \\
\end{aligned}
$$  

By choosing the adaptive law:  

$$ \dot{\hat{a}} = -\Gamma \cdot  \begin{bmatrix} \ddot{q}_{r} \\ \dot{q}_{r} \\ \sin{q} \end{bmatrix} ^{T} \cdot s$$  

, we get  

$$ \dot{V} = -\left(a_2 + K_d\right)s^2 $$  

By Barbalat’s lemma, if $s \in \mathcal{L}_2 \cap \mathcal{L} _\infty$ and $\dot{s} \in \mathcal{L} _\infty$ , then $s \to 0$ .  

$s \in \mathcal{L}_2 \cap \mathcal{L} _\infty$ from $V$ and $\dot{V}$ .  

$\dot{s} \in \mathcal{L} _\infty$ from $\dot{s}$ .


 $s \to 0$, which implies $e \to 0$ and $\dot e \to 0$. Here we see the advantage of using the variable s; it simplifies the lyapunov analysis because if $s \to 0$ so does $e$ and $\dot{e}$

## Generation of a desired setpoint  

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

## Testing with a constant reference point

Tests were conducted where
$k=10$, $K_d=1$, $K_p=6$,
$\Gamma=\text{diag} \left(1,10,10\right) $, the initial guess of a being $10\cdot a$ 

and $q_d$ was stepped between the values
$-60^\circ$, $+60^\circ$ and $0^\circ$.

<img width="600" height="800" alt="bilde" src="https://github.com/user-attachments/assets/9b439878-e5ce-4fcf-b5b5-6d2d37f7395c" />

The behaviour of the controller coefficient estimates:

<img width="1000" height="800" alt="bilde" src="https://github.com/user-attachments/assets/1dc3801d-22d2-4daf-a05a-b91a8e1b9bd5" />

A similar test was conducted, only now, measurement noise was added to q. 

<img width="600" height="800" alt="bilde" src="https://github.com/user-attachments/assets/f1159c23-2086-41c4-a4a2-91dea59d1ca5" />







