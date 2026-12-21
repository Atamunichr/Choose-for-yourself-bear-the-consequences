"""MentorPi S02 接口检查。仅用 Python 标准库。"""
import json
import sys
import math
from pathlib import Path

DIRS = 'front front_left left rear_left rear rear_right right front_right'.split()
def need(ok, field):
    if not ok:
        raise ValueError(field)
def number(x):
    return type(x) in (float, int) and math.isfinite(x)
def check(kind, p):
    need(isinstance(p,dict),'每行应为一个 JSON 对象')
    need(type(p['t_ns']) is int and p['t_ns']>0, 't_ns 应为正整数纳秒')
    if kind in ('sectors','auto','status'):
        need(type(p['scan_id']) is int and p['scan_id']>=(-1 if kind=='status' else 0),'scan_id')
    if kind in ('status','keys'):
        need(type(p['seq']) is int and p['seq']>=0,'seq')
    if kind in ('status','auto'):
        need(isinstance(p['reason'],str) and p['reason'].strip(),'reason')
        v,w = p['v'],p['w']
        need(number(v) and abs(v)<=0.16,'v 超限或不是数字')
        need(number(w) and abs(w)<=0.45,'w 超限或不是数字')
        need(not (v and w),'本次只做直行或原地转向')
    if kind=='keys':
        need(isinstance(p['session'],str) and p['session'].strip(),'session')
        need(p['key'] in ('W','S','A','D','NONE'),'key')
        need(p['event'] in ('M','P','X','R','ESTOP','NONE'),'event')
        need(type(p['focus']) is bool,'focus')
        need((p['focus'] and p['event']=='NONE') or p['key']=='NONE','失焦或发事件时 key 必须为 NONE')
    elif kind=='sectors':
        need(p['dirs']==DIRS,'dirs 顺序')
        for k in ('d_m','valid','n'):
            need(isinstance(p[k],list) and len(p[k])==8,k+' 应有 8 项')
        for i,(d,b,n) in enumerate(zip(p['d_m'],p['valid'],p['n'])):
            need(type(n) is int and n>=0 and b is (n>0) and
                 ((b and number(d) and d>0) or (not b and d is None)),f'第 {i} 区 d_m、valid、n 不匹配')
    elif kind=='status':
        for k in ('tick','epoch'):
            need(type(p[k]) is int and p[k]>=0,k)
        need(p['mode'] in ('IDLE','MANUAL','AUTO','ESTOP','FAULT'),'mode')
        need(p['dry_run'] is True,'dry_run 必须为 true')
        need(p['mode'] in ('MANUAL','AUTO') or (v==w==0),'锁停或待命时应零速')
    elif kind!='auto':
        raise ValueError('类型只能为 sectors、keys、auto、status')
    return p

def parse(kind,line):
    return check(kind,json.loads(line))

def verify(kind,path):
    prev={}
    count=0
    with Path(path).open(encoding='utf-8-sig') as f:
        for i,line in enumerate(f,1):
            if not line.strip():
                continue
            try:
                p=parse(kind,line)
                if kind!='status':
                    field='seq' if kind=='keys' else 'scan_id'
                    key=p['session'] if kind=='keys' else kind
                    need(p[field]>prev.get(key,-1),field+' 应递增')
                    prev[key]=p[field]
                count+=1
            except (ValueError,KeyError,TypeError,OverflowError) as e:
                sys.exit(f'{path} 第 {i} 行有误：{e}')
    if not count:
        sys.exit(f'{path} 没有数据')
    print(f'通过  {kind}  {count} 条')

if __name__=='__main__':
    if len(sys.argv)==1:
        for kind in ('sectors','keys','auto','status'):
            verify(kind,Path(__file__).parent/(kind+'.jsonl'))
    elif len(sys.argv)==3:
        verify(sys.argv[1],sys.argv[2])
    else:
        sys.exit('python contract.py 类型 文件名')
