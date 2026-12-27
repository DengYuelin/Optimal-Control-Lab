"""Independent NumPy condensation and CasADi QP on each RTI packet."""
import numpy as np
from generate import H, Q, R, BOUND, model, qp


class Replay:
    def __init__(self):
        self.step,self.jac = model()
        self.solve = qp()

    def __call__(self,prior,x,warm,road,width):
        nom = np.asarray(prior)
        err = np.asarray(x)-nom
        S = np.zeros((5,2*H))
        A,z,b = [],[],[]
        for i,u in enumerate(warm):
            y,J = self.jac(nom,u,road[i,4])
            nom = np.asarray(y).ravel()
            J = np.asarray(J)
            S = J[:,:5]@S
            S[:,2*i:2*i+2] += J[:,5:]
            err = J[:,:5]@err
            A.append(S)
            z.extend(nom+err-np.r_[0,road[i,7:11]])
            b.append(nom[1]+err[1])
        M = np.vstack(A)
        W = M.T*np.tile(Q,H)
        r = np.tile(R,H)
        lb,ub = [np.tile(edge,H)-warm.ravel() for edge in BOUND]
        L,U = -width-np.array(b),width-np.array(b)
        Hess,g,F = W@M+np.diag(r), W@z+r*warm.ravel(), M[1::5,:]
        free = x[1]+.04*max(0.,x[3]-.12)*np.sin(x[2])
        braking = np.clip([-.75*x[1]-.58*x[2]+road[0,10],-1.5],*BOUND)
        if abs(free)>width+1.e-6 and x[1]*np.sin(x[2])>=0:
            return braking
        d,lam,eta = [np.asarray(y).ravel() for y in self.solve(Hess,g,F,L,U,lb,ub)]
        # Infeasible or unfinished QPs must also match the deployed policy.
        a = np.r_[d,F@d]
        multipliers = np.r_[lam,eta]
        low,high = np.r_[lb,L],np.r_[ub,U]
        gap = np.where(multipliers>0,high-a,a-low)
        valid = (np.all(a>=low-1.e-6) and np.all(a<=high+1.e-6)
                 and np.max(abs(gap*multipliers))<1.e-5
                 and np.max(abs(Hess@d+g+lam+F.T@eta))<1.e-5)
        d = np.asarray(d).reshape(H,2)

        def score(plan):
            p = np.asarray(x)
            J,gap = 0.,0.
            for i,u in enumerate(plan):
                p = np.asarray(self.step(p,u,road[i,4])).ravel()
                e = p[1:]-road[i,7:11]
                J += .5*(Q[1:]@(e**2)+R@(u**2))
                gap = max(gap,abs(p[1])-width)
            return J,gap

        old,delta = score(warm)
        if valid and np.max(abs(d))>=1.e-4:
            for alpha in (1.,.5,.25,.125,.0625):
                test = np.clip(warm+alpha*d,*BOUND)
                cost,violation = score(test)
                if (delta>1.e-6 and violation<delta) or (violation<=1.e-6 and cost<old):
                    if violation>1.e-6:
                        break
                    return test[0]
        if delta>1.e-6:
            return braking
        return warm[0]
