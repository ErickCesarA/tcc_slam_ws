#!/usr/bin/env python3
"""Comparações descritivas dos experimentos nominais 1–63; somente leitura das fontes."""
import argparse, csv, itertools, json, math, statistics as st, sys
from pathlib import Path
from datetime import datetime
from html import escape

METODOS=('graph','rbpf','ekf')
MODOS=('fronteiras','rota_fixa')
NOMES={'graph':'GraphSLAM','rbpf':'RBPF-SLAM','ekf':'EKF-SLAM','fronteiras':'Fronteiras','rota_fixa':'Rota fixa'}
def grupos():
    return {(m,p,w):list(range(i,i+3)) for p,modo in enumerate(MODOS) for q,m in enumerate(METODOS) for w in range(1,5) if (i:=1+36*p+12*q+3*(w-1))<=63 } # p é índice da modalidade

def plano():
    g=grupos(); out=[]
    for (m,p,w),ids in g.items(): out.append(('repeticoes',f'{m}_{MODOS[p]}_m{w}',[(f'Exp {i:03}',[i]) for i in ids]))
    for p in range(2):
        for w in range(1,5): out.append(('metodos',f'{MODOS[p]}_m{w}',[(NOMES[m],g[m,p,w]) for m in METODOS if (m,p,w) in g]))
    for m in METODOS:
        for w in range(1,5):
            if (m,1,w) in g: out.append(('movimentacoes',f'{m}_m{w}',[(NOMES[MODOS[p]],g[m,p,w]) for p in range(2)]))
    return out

def num(x):
    try:
        v=float(x); return v if math.isfinite(v) else None
    except (TypeError,ValueError): return None

def yes(x): return str(x).lower().strip() in ('true','1','sim','yes')
def write_csv(path,rows,fields):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=fields); wr.writeheader(); wr.writerows(rows)
def txt(x): return '—' if x is None else f'{x:.4g}' if isinstance(x,float) else str(x)
def table(rows,fields):
    return '<table><thead><tr>'+''.join('<th>'+escape(f)+'</th>' for f in fields)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+escape(txt(r.get(f)))+'</td>' for f in fields)+'</tr>' for r in rows)+'</tbody></table>'
def html(path,title,body):
    path.write_text('<!doctype html><html lang="pt-BR"><meta charset="utf-8"><title>'+escape(title)+'</title><style>body{font:15px system-ui;max-width:1250px;margin:40px auto;padding:0 20px;color:#243343}table{border-collapse:collapse;width:100%;font-size:13px}td,th{border-bottom:1px solid #ddd;padding:8px;text-align:left}th{background:#e8eff5}img{max-width:100%}a{color:#175a91}.warn{background:#fff0d7;padding:14px}section{overflow:auto}</style><h1>'+escape(title)+'</h1>'+body+'</html>',encoding='utf-8')

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--workspace',type=Path,default=Path.home()/'tcc_slam_ws'); ap.add_argument('--simular',action='store_true'); ap.add_argument('--sem-graficos',action='store_true'); args=ap.parse_args()
    ws=args.workspace.resolve(); jobs=plano(); assert len(jobs)==38
    if args.simular:
        for cat,n,gs in jobs: print(cat,n,gs)
        return 0
    sys.path.insert(0,str(ws))
    from experimento_paths import localizar_experimento
    from comparar_experimento import METRICAS,METRICAS_ROTA
    # Usar nomes, unidades e definições do comparador existente.
    metrics={k:(t,u) for k,t,u,_ in METRICAS+METRICAS_ROTA}
    metrics.update({'mapa_area_final_m2':('Área conhecida final','m²'),'exploracao_taxa_sucesso_percentual':('Taxa de sucesso dos objetivos','%')})
    common={k for k,*_ in METRICAS if k.startswith(('slam_','geometria_','mapa_'))} | {'mapa_area_final_m2','experimento_duracao_analisada_s','exploracao_eficiencia_m2_por_m'}
    expected={i:(m,MODOS[p],w) for (m,p,w),ids in grupos().items() for i in ids}
    data={}; audit=[]
    for i in range(1,64):
        m,modo,w=expected[i]; errors=[]; warnings=[]; manifest={}; row={}
        try:
            b,r=localizar_experimento(ws,i)
            manifest=json.loads((b/'manifest.json').read_text());
            with (r/'metricas.csv').open(encoding='utf-8-sig',newline='') as f: rows=list(csv.DictReader(f))
            if len(rows)!=1: raise ValueError('metricas.csv deve conter exatamente uma linha')
            row=rows[0]
            if manifest.get('slam_method')!=m or str(manifest.get('map_id'))!=str(w) or manifest.get('modo_experimento')!=modo: errors.append('Identidade incompatível com o plano')
            if row.get('experimento_metodo_slam')!=m or row.get('experimento_modo_movimentacao')!=modo: errors.append('Identidade incompatível nas métricas')
            if not yes(row.get('experimento_intervalo_completo')): errors.append('Intervalo incompleto ou não confirmado')
            if manifest.get('perfil_sensores') not in ('nominal',None): errors.append('Perfil sensorial não nominal')
            if not manifest.get('perfil_sensores'): warnings.append('Perfil sensorial não documentado')
            if modo=='rota_fixa' and manifest.get('rota_concluida') is not True: errors.append('Conclusão da rota não confirmada')
            if modo=='rota_fixa' and not manifest.get('rota_sha256'): warnings.append('Hash da rota ausente')
            if modo=='fronteiras' and num(manifest.get('duracao_configurada_s')) is None: warnings.append('Duração programada ausente')
            if not manifest.get('hashes_configuracao_sha256'): warnings.append('Hashes de configuração ausentes')
            if not row.get('experimento_alinhamento'): warnings.append('Alinhamento ausente')
            if num(row.get('slam_ATE_m_RMSE')) is None: warnings.append('ATE posicional indisponível')
        except Exception as exc: errors.append(str(exc))
        data[i]=(manifest,row,errors,warnings)
        audit.append(dict(id=i,metodo=m,mapa=w,movimentacao=modo,status='excluido' if errors else 'disponivel',erros='; '.join(errors),avisos='; '.join(warnings),rota_sha256=manifest.get('rota_sha256'),nav2_sha256=(manifest.get('hashes_configuracao_sha256') or {}).get('nav2_yaml')))
    dest=ws/'results'/'comparacoes_1_63'/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); dest.mkdir(parents=True)
    write_csv(dest/'auditoria.csv',audit,list(audit[0]))
    if not args.sem_graficos:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    all_stats=[]; index=[]
    for cat,name,gs in jobs:
        folder=dest/cat/name; folder.mkdir(parents=True)
        ids=[i for _,g in gs for i in g]; valid=[i for i in ids if not data[i][2]]; notes=[]; conflicts=[]
        if len(valid)!=len(ids): notes.append('Grupo incompleto: IDs excluídos '+str(sorted(set(ids)-set(valid))))
        for i in valid: notes.extend(f'Exp {i}: {v}' for v in data[i][3])
        def check(label, subset, getter):
            vals=[getter(data[i][0],data[i][1]) for i in subset]
            known={str(v) for v in vals if v is not None and v!=''}
            if len(known)>1: conflicts.append(label+' divergente')
            if subset and len([v for v in vals if v is None or v=='']): notes.append(label+' não confirmado em todas as execuções')
        for key in ('mundo_sdf','modelo_xacro','nav2_yaml'):
            check(key,valid,lambda a,b:(a.get('hashes_configuracao_sha256') or {}).get(key))
        check('Alinhamento',valid,lambda a,b:b.get('experimento_alinhamento'))
        fronts=[i for i in valid if expected[i][1]=='fronteiras']; routes=[i for i in valid if expected[i][1]=='rota_fixa']
        check('Duração de fronteiras',fronts,lambda a,b:num(a.get('duracao_configurada_s')))
        check('Versão da exploração de fronteiras',fronts,lambda a,b:(a.get('hashes_configuracao_sha256') or {}).get('frontier_explorer_py'))
        check('Hash da rota fixa',routes,lambda a,b:a.get('rota_sha256'))
        # O manifesto histórico não registra todos os parâmetros específicos de SLAM.
        notes.append('Proveniência parcial: hashes históricos não certificam código instalado nem parâmetros específicos de cada SLAM. Verificar alterações de versão antes de concluir.')
        status='incompleto' if len(valid)!=len(ids) else 'heterogeneo' if conflicts else 'descritivo_com_ressalvas'
        if cat=='movimentacoes': notes.append('Duração fixa vs. término por objetivo: ATE, cobertura e distância referem-se a exposições e trajetórias diferentes. Comparação descritiva, não teste causal.')
        if routes: notes.append('ROUTE_COMPLETED é sucesso declarado pelo Nav2, não confirmação física via ground truth.')
        notes.append('n pequeno; médias de execuções independentes, sem pareamento ou teste de significância. Valores ausentes não são zeros.')
        keys= list(metrics) if cat!='movimentacoes' else [k for k in metrics if k in common]
        if cat!='movimentacoes':
            allowed={k for k,*_ in (METRICAS_ROTA if routes and not fronts else METRICAS)} | {'mapa_area_final_m2'}
            keys=[k for k in keys if k in allowed]
        stats=[]; individual=[]; deltas=[]; images=[]
        for k in keys:
            title,unit=metrics[k]; points=[]
            for label,group in gs:
                vals=[]
                for i in group:
                    if i not in valid: continue
                    row=data[i][1]; v=num(row.get(k))
                    if k.startswith('geometria_') and row.get('geometria_status')!='ok': v=None
                    if v is not None: vals.append(v); individual.append(dict(grupo=label,id=i,metrica=k,valor=v,unidade=unit))
                points.append(vals)
            if not any(points): continue
            for (label,group),v in zip(gs,points):
                mean=st.mean(v) if v else None; sd=st.stdev(v) if len(v)>1 else None
                stats.append(dict(grupo=label,ids=' '.join(map(str,group)),metrica=k,descricao=title,unidade=unit,n=len(v),media=mean,dp=sd,mediana=st.median(v) if v else None,minimo=min(v) if v else None,maximo=max(v) if v else None,cv_pct=100*sd/abs(mean) if sd is not None and mean else None))
            if cat!='repeticoes':
                for a,b in itertools.combinations(range(len(gs)),2):
                    if points[a] and points[b]:
                        x,y=st.mean(points[a]),st.mean(points[b]); deltas.append(dict(metrica=k,unidade=unit,grupo_a=gs[a][0],grupo_b=gs[b][0],media_a=x,media_b=y,diferenca_b_menos_a=y-x,variacao_pct=100*(y-x)/abs(x) if x else None))
            if not args.sem_graficos and k in {'slam_ATE_m_RMSE','slam_ATE_angular_graus_RMSE','slam_RPE_1s_translacao_m_RMSE','geometria_iou_global','geometria_iou_conhecido','mapa_variacao_area_conhecida_m2','mapa_taxa_media_m2_s','rota_tempo_execucao_s','rota_distancia_real_m','geometria_cobertura_conhecida_pct'}:
                fig,ax=plt.subplots(figsize=(7,4))
                for j,v in enumerate(points):
                    if v:
                        ax.scatter([j+(h-(len(v)-1)/2)*.06 for h in range(len(v))],v,zorder=3)
                        ax.plot([j-.2,j+.2],[st.mean(v)]*2,color='black')
                        if len(v)>1: ax.errorbar(j,st.mean(v),yerr=st.stdev(v),fmt='none',capsize=5,color='black')
                ax.set_xticks(range(len(gs)),[g[0] for g in gs]); ax.set_ylabel(unit or 'Valor'); ax.set_title(title); ax.grid(axis='y',alpha=.25); fig.tight_layout(); fn=k+'.png'; fig.savefig(folder/fn,dpi=125); plt.close(fig); images.append(fn)
        # Repetibilidade: cada ID tem sua série individual e um agregado de todas as repetições.
        if cat=='repeticoes':
            for k in keys:
                v=[r['valor'] for r in individual if r['metrica']==k];
                if not v: continue
                mean=st.mean(v); sd=st.stdev(v) if len(v)>1 else None; title,unit=metrics[k]
                stats.append(dict(grupo='Todas as repetições',ids=' '.join(map(str,ids)),metrica=k,descricao=title,unidade=unit,n=len(v),media=mean,dp=sd,mediana=st.median(v),minimo=min(v),maximo=max(v),cv_pct=100*sd/abs(mean) if sd is not None and mean else None))
        fields=['grupo','ids','metrica','descricao','unidade','n','media','dp','mediana','minimo','maximo','cv_pct']
        write_csv(folder/'estatisticas.csv',stats,fields); write_csv(folder/'valores_individuais.csv',individual,['grupo','id','metrica','valor','unidade']); write_csv(folder/'diferencas.csv',deltas,['metrica','unidade','grupo_a','grupo_b','media_a','media_b','diferenca_b_menos_a','variacao_pct'])
        (folder/'auditoria.json').write_text(json.dumps(dict(status=status,ids=ids,validos=valid,conflitos=conflicts,avisos=notes),ensure_ascii=False,indent=2))
        html(folder/'relatorio.html',cat+' — '+name,'<p><a href="../../index.html">Voltar ao índice</a></p><div class="warn"><b>'+escape(status)+'</b><p>'+escape('; '.join(conflicts+notes))+'</p></div><section>'+table(stats,fields)+'</section>'+''.join('<p><img src="'+escape(f)+'"></p>' for f in images))
        all_stats.extend(dict(categoria=cat,comparacao=name,status=status,**r) for r in stats); index.append(dict(categoria=cat,comparacao=name,status=status,ids=' '.join(map(str,ids)),n_validos=len(valid),conflitos='; '.join(conflicts)))
        print(cat,name,status,flush=True)
    write_csv(dest/'resumo_comparacoes.csv',index,list(index[0])); write_csv(dest/'estatisticas_consolidadas.csv',all_stats,['categoria','comparacao','status']+fields)
    html(dest/'index.html','Comparações dos experimentos 1–63','<p>38 comparações planejadas. Resultados descritivos; ver auditoria antes de interpretar. <a href="auditoria.csv">Auditoria individual</a> · <a href="estatisticas_consolidadas.csv">Estatísticas consolidadas</a></p>'+''.join('<p><a href="'+r['categoria']+'/'+r['comparacao']+'/relatorio.html">'+escape(r['categoria']+' — '+r['comparacao'])+'</a> | '+escape(r['status'])+' | '+str(r['n_validos'])+' IDs válidos | '+escape(r['conflitos'])+'</p>' for r in index))
    print('Relatórios:',dest/'index.html'); return 0
if __name__=='__main__': sys.exit(main())
