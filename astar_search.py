"""
Game Character Pathfinding using A* Search Algorithm
8-directional movement over a heterogeneous-terrain M x N grid.

Terrain symbols and their default movement weights (multiplier applied to
the step length):
    '.'  Paved road / flat ground   1.0
    'M'  Mud / swamp                3.0
    'W'  Deep water / dense forest  5.0
    'D'  Danger / enemy zone        8.0
    'X'  Solid wall / obstacle      impassable

Step length is 1.0 for an orthogonal move and sqrt(2) for a diagonal move,
so e.g. a diagonal step into mud costs 3.0 * 1.414 = 4.242.

Heuristic: octile distance scaled by the cheapest terrain weight on the map,
which is admissible and consistent because no move can ever be cheaper.

Usage:
    python astar_search.py

"""

import tkinter as tk
from tkinter import ttk, messagebox
import heapq, math

SQRT2 = math.sqrt(2.0)
TERRAINS = {
    '.': ('Road / Flat', 1.0, '#F5F7FA'),
    'M': ('Mud / Swamp', 3.0, '#D7BDE2'),
    'W': ('Deep Water / Dense Forest', 5.0, '#AED6F1'),
    'D': ('Danger Zone', 8.0, '#F5B7B1'),
    'X': ('Wall / Obstacle', math.inf, '#344054'),
}
DEMO = [
    '..........','..XXXX.MM.','..X..X.MM.','..X..XWWW.',
    '..X...WWW.','.DDX..WW..','.DDX......','..XXXXXX..',
    '..........','..........'
]

class Grid:
    def __init__(self, rows, costs):
        self.rows=[list(r) for r in rows]
        self.m=len(self.rows)
        self.n=len(self.rows[0])
        self.costs=costs

    def inside(self,p):
        return 0<=p[0]<self.m and 0<=p[1]<self.n
    
    def passable(self,p):
        return self.inside(p) and math.isfinite(self.costs[self.rows[p[0]][p[1]]])
    
    def neighbors(self,p):
        x,y=p
        for dx,dy,step in ((-1,0,1),(1,0,1),(0,-1,1),(0,1,1),(-1,-1,SQRT2),(-1,1,SQRT2),(1,-1,SQRT2),(1,1,SQRT2)):
            q=(x+dx,y+dy)
            if not self.passable(q):
                continue
            if dx and dy and not (self.passable((x+dx,y)) and self.passable((x,y+dy))):
                continue
            yield q, step*self.costs[self.rows[q[0]][q[1]]]

def octile(a,b,w=1.0):
    dx,dy=abs(a[0]-b[0]),abs(a[1]-b[1])
    return w*(max(dx,dy)+(SQRT2-1)*min(dx,dy))

def astar(grid,start,goal,record=False):
    if not grid.passable(start) or not grid.passable(goal):
        return None,math.inf,0,[]
    w=min(v for v in grid.costs.values() if math.isfinite(v))
    g={start:0.0}
    parent={start:None}
    closed=set()
    order=[]
    pq=[(octile(start,goal,w),0.0,start)]
    while pq:
        _,gc,cur=heapq.heappop(pq)
        if cur in closed:
            continue
        closed.add(cur)
        order.append(cur)
        if cur==goal:
            path=[]
            n=goal
            while n is not None:
                path.append(n)
                n=parent[n]
            return path[::-1],gc,len(order),order
        for nxt,step in grid.neighbors(cur):
            if nxt in closed:
                continue
            ng=gc+step
            if ng<g.get(nxt,math.inf):
                g[nxt]=ng
                parent[nxt]=cur
                heapq.heappush(pq,(ng+octile(nxt,goal,w),ng,nxt))
    return None,math.inf,len(order),order

class App:
    def __init__(self,root):
        self.root=root
        root.title('Game Character Pathfinding')
        root.geometry('1250x800')
        root.minsize(1000,650)
        self.rows=self.cols=10
        self.data=[list(r) for r in DEMO]
        self.start=(0,0)
        self.goal=(9,9)
        self.tool='.'
        self.mode='paint'
        self.path=[]
        self.closed=[]
        self.animating=False
        self.cost_vars={s:tk.StringVar(value=str(v)) for s,(_,v,_) in TERRAINS.items() if s!='X'}
        self.status=tk.StringVar(value='Ready - paint the map or load the demo, then run A*.')
        self.metrics={k:tk.StringVar(value='—') for k in ('cells','steps','cost','expanded')}
        self.build()
        self.draw()

    def build(self):
        root=ttk.Frame(self.root,padding=14)
        root.pack(fill='both',expand=True)
        ttk.Label(root,text='Game Character Pathfinding',font=('Segoe UI',22,'bold')).pack(anchor='w')
        ttk.Label(root,text='A* Search Visualizer').pack(anchor='w',pady=(0,12))
        body=ttk.Frame(root)
        body.pack(fill='both',expand=True)

        left=ttk.Frame(body)
        left.pack(side='left',fill='both',expand=True)
        self.canvas=tk.Canvas(left,bg='white',highlightthickness=1,highlightbackground='#D0D5DD')
        self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Button-1>',self.click)
        self.canvas.bind('<B1-Motion>',self.drag)
        self.canvas.bind('<Configure>',lambda e:self.draw())
        right=ttk.Frame(body, width=300)
        right.pack(side='right',fill='y',padx=(14,0))
        right.pack_propagate(False)
        right_canvas=tk.Canvas(right,highlightthickness=0,borderwidth=0)

        # Vertical scrollbar controls the canvas.
        right_scrollbar=ttk.Scrollbar(right,orient='vertical',command=right_canvas.yview)
        right_canvas.configure(yscrollcommand=right_scrollbar.set)
        right_canvas.pack(side='left',fill='both',expand=True)
        right_scrollbar.pack(side='right',fill='y')
        right_content=ttk.Frame(right_canvas)
        right_window=right_canvas.create_window((0,0),window=right_content,anchor='nw')

        def update_scroll_region(event=None):
            right_canvas.configure(scrollregion=right_canvas.bbox('all'))
        def resize_right_content(event):
            right_canvas.itemconfigure(right_window,width=event.width)

        right_content.bind('<Configure>',update_scroll_region)
        right_canvas.bind('<Configure>',resize_right_content)

        def scroll_right(event):
            right_canvas.yview_scroll(-1 * int(event.delta / 120),'units')

        def enable_scroll(event):
            right_canvas.bind_all('<MouseWheel>',scroll_right)

        def disable_scroll(event):
            right_canvas.unbind_all('<MouseWheel>')

        right_canvas.bind('<Enter>',enable_scroll)
        right_canvas.bind('<Leave>',disable_scroll)
        right_content.bind('<Enter>',enable_scroll)
        right_content.bind('<Leave>',disable_scroll)
        right=right_content

        f=ttk.LabelFrame(right,text='Terrain',padding=9)
        f.pack(fill='x',pady=(0,8))
        for s,(name,w,color) in TERRAINS.items():
            row=ttk.Frame(f)
            row.pack(fill='x',pady=2)
            b=tk.Button(row,text=s,width=4,bg=color,relief='flat',command=lambda x=s:self.select(x))
            b.pack(side='left')
            setattr(self,'b_'+s,b)
            ttk.Label(row,text=name).pack(side='left',padx=7)
            ttk.Label(row,text='∞' if s=='X' else str(w)).pack(side='right')

        f=ttk.LabelFrame(right,text='Mode',padding=9)
        f.pack(fill='x',pady=8)
        self.modevar=tk.StringVar(value='paint')
        for text,val in [('Paint terrain','paint'),('Set start','start'),('Set goal','goal')]:
            ttk.Radiobutton(f,text=text,variable=self.modevar,value=val,command=self.mode_changed).pack(anchor='w')

        f=ttk.LabelFrame(right,text='Controls',padding=9)
        f.pack(fill='x',pady=8)
        for text,cmd in [('Run A*',self.run),('Animate Search',self.animate),('Load Demo',self.demo),('Clear Path',self.clear_path),('Clear Map',self.clear_map)]:
            ttk.Button(f,text=text,command=cmd).pack(fill='x',pady=2)

        f=ttk.LabelFrame(right,text='Grid Size',padding=9)
        f.pack(fill='x',pady=8)
        r=ttk.Frame(f)
        r.pack(fill='x')
        ttk.Label(r,text='Rows').pack(side='left')
        self.rv=tk.IntVar(value=10)
        ttk.Spinbox(r,from_=3,to=30,textvariable=self.rv,width=5).pack(side='left',padx=5)
        ttk.Label(r,text='Cols').pack(side='left',padx=(12,0)); self.cv=tk.IntVar(value=10)
        ttk.Spinbox(r,from_=3,to=30,textvariable=self.cv,width=5).pack(side='left',padx=5)
        ttk.Button(f,text='Apply',command=self.resize).pack(fill='x',pady=(7,0))

        f=ttk.LabelFrame(right,text='Custom Costs',padding=9)
        f.pack(fill='x',pady=8)
        for s in '.MWD':
            r=ttk.Frame(f); r.pack(fill='x',pady=1)
            ttk.Label(r,text=s).pack(side='left')
            ttk.Entry(r,textvariable=self.cost_vars[s],width=8).pack(side='right')

        f=ttk.LabelFrame(right,text='Results',padding=9)
        f.pack(fill='x',pady=8)
        for label,key in [('Path cells','cells'),('Movement steps','steps'),('Total cost','cost'),('Nodes expanded','expanded')]:
            r=ttk.Frame(f)
            r.pack(fill='x',pady=2)
            ttk.Label(r,text=label).pack(side='left')
            ttk.Label(r,textvariable=self.metrics[key],font=('Segoe UI',13,'bold')).pack(side='right')
        ttk.Label(root,textvariable=self.status,relief='sunken',anchor='w',padding=6).pack(fill='x',pady=(10,0))

    def select(self,s):
        self.tool=s
        self.modevar.set('paint')
        self.mode='paint'

    def mode_changed(self):
        self.mode=self.modevar.get()

    def costs(self):
        c={}
        for s in '.MWD':
            try:
                c[s]=float(self.cost_vars[s].get())
                assert c[s]>0
            except:
                raise ValueError(f'Invalid cost for {s}. Enter a positive number.')
        c['X']=math.inf
        return c
    
    def grid(self):
        return Grid([''.join(r) for r in self.data],self.costs())
    
    def cell(self,e):
        ox,oy=self.origin; c=int((e.x-ox)/self.cs)
        r=int((e.y-oy)/self.cs)
        return (r,c) if 0<=r<self.rows and 0<=c<self.cols else None
    
    def click(self,e):
        if not self.animating and (p:=self.cell(e)):
            self.paint(p)

    def drag(self,e):
        if not self.animating and self.mode=='paint' and (p:=self.cell(e)):
            self.paint(p)

    def paint(self,p):
        r,c=p
        if self.mode=='start':
            if self.data[r][c]=='X':
                return
            self.start=p
        elif self.mode=='goal':
            if self.data[r][c]=='X':
                return
            self.goal=p
        elif p not in (self.start,self.goal):
            self.data[r][c]=self.tool
        self.clear_path(False)
        self.draw()

    def draw(self):
        self.canvas.delete('all')
        w=max(20,min(65,int(min(max(1,self.canvas.winfo_width())/self.cols,max(1,self.canvas.winfo_height())/self.rows))))
        self.cs=w
        tw,th=w*self.cols,w*self.rows
        ox=max(5,(self.canvas.winfo_width()-tw)//2)
        oy=max(5,(self.canvas.winfo_height()-th)//2)
        self.origin=(ox,oy)
        closed=set(self.closed)
        path=set(self.path)
        for r in range(self.rows):
            for c in range(self.cols):
                x1,y1=ox+c*w,oy+r*w
                x2,y2=x1+w,y1+w
                s=self.data[r][c]
                fill=TERRAINS[s][2]
                if (r,c) in closed:
                    fill='#E4E7EC'
                if (r,c) in path:
                    fill='#FDE68A'
                self.canvas.create_rectangle(x1,y1,x2,y2,fill=fill,outline='#98A2B3')
                if s!='.':
                    self.canvas.create_text((x1+x2)/2,(y1+y2)/2,text=s,font=('Segoe UI',max(9,w//3),'bold'),fill='white' if s=='X' else '#344054')
                if (r,c)==self.start:
                    self.canvas.create_oval(x1+w*.18,y1+w*.18,x2-w*.18,y2-w*.18,fill='#12B76A',outline=''); self.canvas.create_text((x1+x2)/2,(y1+y2)/2,text='S',fill='white',font=('Segoe UI',max(10,w//3),'bold'))
                if (r,c)==self.goal:
                    self.canvas.create_oval(x1+w*.18,y1+w*.18,x2-w*.18,y2-w*.18,fill='#F04438',outline=''); self.canvas.create_text((x1+x2)/2,(y1+y2)/2,text='G',fill='white',font=('Segoe UI',max(10,w//3),'bold'))

    def clear_path(self,redraw=True):
        self.path=[]
        self.closed=[]
        [v.set('-') for v in self.metrics.values()]
        self.status.set('Path cleared.') if redraw else None
        self.draw() if redraw else None

    def run(self):
        try:
            g=self.grid()
        except ValueError as e:
            messagebox.showerror('Invalid cost',str(e))
            return
        p,c,n,o=astar(g,self.start,self.goal)
        self.closed=o
        if p is None:
            self.path=[]
            self.metrics['cost'].set('∞')
            self.metrics['expanded'].set(str(n))
            self.status.set('No path exists.')
            self.draw()
            return
        self.path=p
        self.metrics['cells'].set(str(len(p)))
        self.metrics['steps'].set(str(len(p)-1))
        self.metrics['cost'].set(f'{c:.3f}')
        self.metrics['expanded'].set(str(n))
        self.status.set(f'Optimal path found - cost {c:.3f}, {n} nodes expanded.')
        self.draw()

    def animate(self):
        try:
            g=self.grid()
        except ValueError as e:
            messagebox.showerror('Invalid cost',str(e))
            return
        p,c,n,o=astar(g,self.start,self.goal)
        if p is None:
            self.run()
            return
        self.animating=True
        self.path=[]
        self.closed=[]
        self.order=o
        self.i=0
        self.final=(p,c,n)
        self.metrics['cells'].set('-')
        self.metrics['steps'].set('-')
        self.metrics['cost'].set('-')
        self.metrics['expanded'].set('0')
        self.step_anim()

    def step_anim(self):
        if self.i<len(self.order):
            self.closed.append(self.order[self.i])
            self.i+=1
            self.metrics['expanded'].set(str(self.i))
            self.status.set(f'Exploring node {self.i}/{len(self.order)}...'); self.draw()
            self.root.after(25,self.step_anim)
        else:
            self.path,c,n=self.final
            self.metrics['cells'].set(str(len(self.path)))
            self.metrics['steps'].set(str(len(self.path)-1))
            self.metrics['cost'].set(f'{c:.3f}')
            self.metrics['expanded'].set(str(n))
            self.status.set(f'Optimal path found - cost {c:.3f}, {n} nodes expanded.')
            self.animating=False
            self.draw()

    def demo(self):
        self.rows=self.cols=10
        self.rv.set(10)
        self.cv.set(10)
        self.data=[list(r) for r in DEMO]
        self.start=(0,0)
        self.goal=(9,9)
        self.clear_path(False)
        self.status.set('Demo loaded. Press Run A*.')
        self.draw()

    def clear_map(self):
        self.data=[['.']*self.cols for _ in range(self.rows)]
        self.start=(0,0)
        self.goal=(self.rows-1,self.cols-1)
        self.clear_path(False)
        self.status.set('Map cleared.')
        self.draw()

    def resize(self):
        try:
            r,c=int(self.rv.get()),int(self.cv.get())
            assert 3<=r<=30 and 3<=c<=30
        except:
            messagebox.showerror('Invalid size','Rows and columns must be between 3 and 30.')
            return
        self.rows,self.cols=r,c
        self.data=[['.']*c for _ in range(r)]
        self.start=(0,0)
        self.goal=(r-1,c-1)
        self.clear_path(False)
        self.status.set(f'Created {r} × {c} grid.')
        self.draw()

if __name__=='__main__':
    root=tk.Tk()
    App(root)
    root.mainloop()