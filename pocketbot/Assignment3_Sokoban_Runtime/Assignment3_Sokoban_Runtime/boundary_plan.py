"""Compile per-move boundary flags for a verified Sokoban plan."""
from sokoban import checked_tape

END_OF_LINE=1
SKIP_FIRST_PREROLL=2
SKIP_SECOND_PREROLL=4
VECTORS={"N":(0,1),"E":(1,0),"S":(0,-1),"W":(-1,0)}
RIGHT={"N":"E","E":"S","S":"W","W":"N"}

def boundary_flags(plan):
    checked_tape(plan) # validates all steps and headings
    board=plan["board"]
    headings={r["id"]:r["heading"] for r in board["robots"]}
    def outside(pos,heading):
        dx,dy=VECTORS[heading]; x,y=pos
        return not (0<=x+dx<board["cols"] and 0<=y+dy<board["rows"])
    flags=[]
    for step in plan["steps"]:
        rid=step["robot_id"]; before=headings[rid]; after=step["heading"]
        bits=END_OF_LINE if outside(step["to"],after) else 0
        if step["command"].upper()=="U":
            if outside(step["from"],before):bits|=SKIP_FIRST_PREROLL
            if outside(step["from"],RIGHT[before]):bits|=SKIP_SECOND_PREROLL
        headings[rid]=after
        flags.append(str(bits))
    return "".join(flags)
