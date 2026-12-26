import math
import tkinter as tk
from tkinter import ttk


def solve(a, b, x, y, sign=1):
    if not all(math.isfinite(v) for v in (a,b,x,y)) or min(a,b)<=0:
        raise ValueError('Enter finite coordinates and positive link lengths.')
    r=math.hypot(x,y)
    if r > a+b+1e-9 or r < abs(a-b)-1e-9:
        return None
    c=max(-1,min(1,(r*r-a*a-b*b)/(2*a*b)))
    q2=sign*math.acos(c)
    q1=0 if r<1e-10 and abs(a-b)<1e-10 else math.atan2(y,x)-math.atan2(b*math.sin(q2),a+b*math.cos(q2))
    return q1,q2

class App:
    def __init__(self, root):
        self.root=root
        root.title('Robotics Lab | 2-DOF Inverse Kinematics')
        root.geometry('1080x700'); root.minsize(760,540)
        root.columnconfigure(0,weight=1); root.rowconfigure(1,weight=1)
        ttk.Label(root,text='2-DOF ROBOTIC ARM SIMULATOR',font=('Arial',20,'bold'),padding=15).grid(row=0,column=0,sticky='w')
        body=ttk.Frame(root,padding=12); body.grid(row=1,column=0,sticky='nsew'); body.columnconfigure(0,weight=1); body.rowconfigure(0,weight=1)
        self.canvas=tk.Canvas(body,bg='#101827',highlightthickness=0); self.canvas.grid(row=0,column=0,sticky='nsew')
        panel=ttk.Frame(body,padding=15); panel.grid(row=0,column=1,sticky='ns')
        self.vars=[tk.StringVar(value=v) for v in ('20','10','19','8')]
        for i,(label,var) in enumerate(zip(('Link 1 (cm)','Link 2 (cm)','Target X (cm)','Target Y (cm)'),self.vars)):
            ttk.Label(panel,text=label).pack(anchor='w',pady=(8,2)); ttk.Entry(panel,textvariable=var,width=24).pack(fill='x')
        self.branch=tk.StringVar(value='Elbow down')
        ttk.Label(panel,text='Configuration').pack(anchor='w',pady=(12,2))
        ttk.Combobox(panel,textvariable=self.branch,values=['Elbow down','Elbow up'],state='readonly').pack(fill='x')
        ttk.Button(panel,text='Calculate',command=self.draw).pack(fill='x',pady=(12,4))
        ttk.Button(panel,text='Reset',command=self.reset).pack(fill='x')
        self.result=tk.StringVar(); ttk.Label(panel,textvariable=self.result,justify='left',font=('Arial',11),wraplength=250).pack(anchor='w',pady=15)
        ttk.Label(panel,text='Click or drag on the plot\nto move the target.\nBlue: link 1   Green: link 2\nRed: target',justify='left').pack(anchor='w')
        self.transform=None
        self.canvas.bind('<Configure>',lambda e:self.draw()); self.canvas.bind('<Button-1>',self.move); self.canvas.bind('<B1-Motion>',self.move)
        for v in self.vars+[self.branch]: v.trace_add('write',lambda *args:self.draw())
        self.draw()
    def reset(self):
        for v,s in zip(self.vars,('20','10','19','8')): v.set(s)
        self.branch.set('Elbow down')
    def move(self,e):
        if self.transform:
            ox,oy,s=self.transform
            self.vars[2].set(f'{(e.x-ox)/s:.2f}'); self.vars[3].set(f'{(oy-e.y)/s:.2f}')
    def draw(self):
        cv=self.canvas; cv.delete('all'); self.transform=None
        try:
            a,b,x,y=map(lambda v:float(v.get()),self.vars)
            sol=solve(a,b,x,y,1 if self.branch.get()=='Elbow down' else -1)
        except (ValueError,OverflowError):
            self.result.set('Enter valid numbers and positive link lengths.'); return
        w,h=cv.winfo_width(),cv.winfo_height(); ox,oy=w/2,h/2
        s=max(1,min(w,h)/2-35)/max(a+b,abs(x),abs(y),1)
        self.transform=ox,oy,s
        def p(x,y):return ox+x*s,oy-y*s
        def circle(x,y,r,**kw):
            u,v=p(x,y); cv.create_oval(u-r,v-r,u+r,v+r,**kw)
        circle(0,0,(a+b)*s,fill='#17332f',outline='#387d70',dash=(5,4))
        if abs(a-b)>0: circle(0,0,abs(a-b)*s,fill='#101827',outline='#a45c60',dash=(4,4))
        step=10**math.floor(math.log10(max(a+b,abs(x),abs(y),1)/3))
        while step*s<28:step*=2
        for i in range(-int(w/(2*s*step)),int(w/(2*s*step))+1):
            u=ox+i*step*s; cv.create_line(u,0,u,h,fill='#263449'); cv.create_text(u+3,oy+13,text=f'{i*step:g}',fill='#94a3b8',anchor='w')
        for i in range(-int(h/(2*s*step)),int(h/(2*s*step))+1):
            v=oy-i*step*s; cv.create_line(0,v,w,v,fill='#263449');
            if i:cv.create_text(ox+5,v-8,text=f'{i*step:g}',fill='#94a3b8',anchor='w')
        cv.create_line(0,oy,w,oy,fill='#64748b'); cv.create_line(ox,0,ox,h,fill='#64748b')
        cv.create_text(w-12,oy-12,text='X',fill='white'); cv.create_text(ox+12,12,text='Y',fill='white')
        cv.create_line(*p(0,0),*p(x,y),fill='#f87171',dash=(4,5))
        r=math.hypot(x,y)
        info=f'Distance: {r:.2f} cm\nMaximum reach: {a+b:.2f} cm\nMinimum reach: {abs(a-b):.2f} cm'
        if sol is not None:
            q1,q2=sol; ex,ey=a*math.cos(q1),a*math.sin(q1); fx,fy=ex+b*math.cos(q1+q2),ey+b*math.sin(q1+q2)
            cv.create_line(*p(0,0),*p(ex,ey),fill='#60a5fa',width=12,capstyle='round'); cv.create_line(*p(ex,ey),*p(fx,fy),fill='#34d399',width=10,capstyle='round')
            for u,v in [(0,0),(ex,ey),(fx,fy)]:circle(u,v,6,fill='#e2e8f0',outline='#475569')
            info=f'REACHABLE\n\nShoulder: {math.degrees(q1):.2f}°\nElbow: {math.degrees(q2):.2f}°\n\n'+info+f'\n\nActual X: {fx:.2f} cm\nActual Y: {fy:.2f} cm\nError: {math.hypot(fx-x,fy-y):.6f} cm'
            if r<1e-10 and abs(a-b)<1e-10:info+='\nShoulder angle is arbitrary here.'
        else:info='UNREACHABLE\n\n'+info
        circle(x,y,9,outline='#f87171',width=2); u,v=p(x,y); cv.create_line(u-13,v,u+13,v,fill='#f87171'); cv.create_line(u,v-13,u,v+13,fill='#f87171'); cv.create_text(u,v-19,text=f'({x:g}, {y:g})',fill='#fca5a5')
        self.result.set(info)

if __name__=='__main__':
    root=tk.Tk(); App(root); root.mainloop()
