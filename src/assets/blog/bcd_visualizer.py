#!/usr/bin/env python3
"""Teaching visualization of ExecuteCellDecomposition, not a C++ port.
Run: python3 bcd_visualizer.py [--show] [--output DIR]
Dependencies: matplotlib, pillow. Coordinates are illustrative pixels.
"""
import argparse
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.animation import FuncAnimation, PillowWriter

# (x, y, width, height); image coordinates, y increases downward.
CELLS = [(0, 0, 4, 10), (4, 0, 5, 3), (4, 7, 5, 3), (9, 0, 5, 10)]
FRAMES = [(-1, [], [], [], 'Before scan', 'No active cells'),
          (0, [0], [], [0], 'IN_BOTTOM_EX | CREATE 0 -> 1', 'ExecuteInnerOpenOperation'),
          (2, [0], [0], [0], 'CEILING / FLOOR | EXTEND 1 -> 1', 'ExecuteCeilOperation / ExecuteFloorOperation'),
          (4, [1, 2], [0], [0, 1, 2], 'IN_BOTTOM | SPLIT 1 -> 2', 'ExecuteOpenOperation; rewrite = false'),
          (6, [1, 2], [1, 2], [0, 1, 2], 'CEILING / FLOOR | EXTEND 1 -> 1', 'Update both active cells'),
          (9, [3], [1, 2], [0, 1, 2, 3], 'OUT_BOTTOM | MERGE 2 -> 1', 'ExecuteCloseOperation; rewrite = false'),
          (12, [3], [3], [0, 1, 2, 3], 'CEILING / FLOOR | EXTEND 1 -> 1', 'Update cell 3 boundaries'),
          (14, [], [3], [0, 1, 2, 3], 'OUT_BOTTOM_EX | FINISH 1 -> 0', 'ExecuteInnerCloseOperation')]

def base(ax, obstacles):
    ax.clear(); ax.set_xlim(-1.5,15.5); ax.set_ylim(11,-1); ax.set_aspect('equal')
    ax.add_patch(Rectangle((0,0),14,10, fill=False, linewidth=2))
    for x,y,w,h in obstacles:
        ax.add_patch(Rectangle((x,y),w,h,facecolor='0.25'))
        ax.text(x+w/2,y+h/2,'Obstacle',ha='center',va='center',color='white',fontsize=9)
    ax.set_xlabel('X / sweep direction →'); ax.set_ylabel('Y (image coordinates)'); ax.set_xticks([0,4,9,14]); ax.set_yticks([0,3,7,10])

def draw(ax, i):
    x,active,old,created,event,op=FRAMES[i]; base(ax,[(4,3,5,4)])
    for j in created:
        a,b,w,h=CELLS[j]; width=max(0,min(w,x-a)); color=f'C{j}'
        if width: ax.add_patch(Rectangle((a,b),width,h,facecolor=color,alpha=.35,edgecolor=color,linewidth=1.5))
        if width>0.8: ax.text(a+width/2,b+h/2,f'Cell {j}',ha='center',va='center',weight='bold')
        if j in active:
            ax.plot([x,x],[b,b+h],color=color,linewidth=5,solid_capstyle='butt')
            ax.scatter([x,x],[b,b+h],color=color,s=32,zorder=5)
            ax.text(x+.13,b+.45,f'C{j}',color=color,fontsize=9,weight='bold')
    ax.axvline(x,linestyle='--',color='0.25',linewidth=1.2)
    ax.set_title(f'{i+1}/8  {event}\n{op}',fontsize=12,pad=12)
    ax.text(0,-.24,f'original_cell_index_slice = {old}\ncell_index_slice = {active}\ncell_graph IDs = {created}',transform=ax.transAxes,va='top',family='monospace',fontsize=10)

def rewrite_draw(ax,i):
    base(ax,[(4,2,5,2),(4,6,5,2)])
    ax.axvline(4,linestyle='--',color='0.25')
    ax.add_patch(Rectangle((0,0),4,10,facecolor='C0',alpha=.3)); ax.text(2,5,'Cell 0',ha='center')
    intervals=[[(0,10,0)],[(0,2,1),(4,10,2)],[(0,2,1),(4,6,2),(8,10,3)]][i]
    for a,b,j in intervals:
        ax.plot([4,4],[a,b],color=f'C{j}',linewidth=6,solid_capstyle='butt'); ax.text(3.8,(a+b)/2,f'C{j}',ha='right',weight='bold')
    if i==1: ax.text(10,8.9,'Second event pending',ha='center',fontsize=9)
    titles=['Before processing x = 4','First split: rewrite = false','Second split: rewrite = true']
    ax.set_title(titles[i],fontsize=13)
    ax.text(0,-.24,f'original_cell_index_slice = [0] (unchanged)\ncell_index_slice = {[[0],[1,2],[1,2,3]][i]}\ncell_graph IDs = {[[0],[0,1,2],[0,1,2,3]][i]}',transform=ax.transAxes,va='top',family='monospace',fontsize=10)

def main():
    p=argparse.ArgumentParser(); p.add_argument('--show',action='store_true'); p.add_argument('--output',type=Path,default=Path('.')); args=p.parse_args(); args.output.mkdir(parents=True,exist_ok=True)
    fig,ax=plt.subplots(figsize=(8,6)); fig.subplots_adjust(bottom=.29,top=.85)
    anim=FuncAnimation(fig,lambda i:draw(ax,i),frames=len(FRAMES),interval=1500,repeat=True)
    anim.save(args.output/'bcd_sweep.gif',writer=PillowWriter(fps=0.8),dpi=105)
    draw(ax,7); fig.savefig(args.output/'bcd_final.png',dpi=150)
    fig2,ax2=plt.subplots(figsize=(8,6)); fig2.subplots_adjust(bottom=.29,top=.85)
    anim2=FuncAnimation(fig2,lambda i:rewrite_draw(ax2,i),frames=3,interval=2200,repeat=True)
    anim2.save(args.output/'bcd_rewrite.gif',writer=PillowWriter(fps=0.5),dpi=105)
    if args.show: plt.show()
    plt.close('all')

if __name__=='__main__': main()