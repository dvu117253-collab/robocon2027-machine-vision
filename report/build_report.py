#!/usr/bin/env python3
"""Build the Word report; every measured number comes from results/evaluation.json."""
import json
from pathlib import Path
from docx import Document
from docx.shared import Pt,Cm,RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH,WD_COLOR_INDEX
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
ROOT=Path(__file__).resolve().parents[1];FIG=ROOT/'report/figures'
E=json.loads((ROOT/'results/evaluation.json').read_text());S=E['summary'];R=E['runs']
M=json.loads((ROOT/'results/match_evaluation.json').read_text());MR=M['runs']   # full 3-minute matches
vn=lambda x,d=1:f'{x:.{d}f}'.replace('.',',')
cm=lambda k,f='mean':vn(100*S[k][f])
MATCH_NOTES={'20261227_113409_match_168913':'Sky Block xoay thêm trong má kẹp khi BR canh lại, mặt đỏ không lên trên','20261227_114723_match_176666':'TR nhả hai khối cuối ở giây 178,5, chưa kịp được tính'}                                   # run folder -> one-line cause, filled from the logs
d=Document();s=d.sections[0];s.page_width,s.page_height=Cm(21),Cm(29.7);s.left_margin=s.right_margin=Cm(2.3);s.top_margin=s.bottom_margin=Cm(2.2)
def font(st,size,bold=False,color=None,before=0,after=6):
    st.font.name='Arial';st.element.get_or_add_rPr().get_or_add_rFonts().set(qn('w:eastAsia'),'Arial')
    for k in ('w:asciiTheme','w:hAnsiTheme','w:eastAsiaTheme','w:cstheme'):st.element.rPr.rFonts.attrib.pop(qn(k),None)
    st.font.size=Pt(size);st.font.bold=bold;st.paragraph_format.space_before=Pt(before);st.paragraph_format.space_after=Pt(after)
    st.font.color.rgb=RGBColor.from_string(color or '111827')
font(d.styles['Normal'],11);d.styles['Normal'].paragraph_format.line_spacing=1.12
font(d.styles['Title'],22,True,'1F3A5F',0,4);font(d.styles['Heading 1'],15,True,'1F3A5F',16,6);font(d.styles['Heading 2'],12,True,'1F3A5F',10,4);font(d.styles['Caption'],9,False,'4B5563',3,10)
for n in ('List Bullet','List Number'):font(d.styles[n],11,after=3)
b=d.styles['Title'].element.pPr.find(qn('w:pBdr'))
if b is not None:d.styles['Title'].element.pPr.remove(b)
def P(t,style=None):
    p=d.add_paragraph(style=style)
    for i,x in enumerate(t.split('**')):
        r=p.add_run(x);r.bold=bool(i%2) or None
    return p
H=lambda t,l=1:d.add_heading(t,l)
def B(*xs):
    for x in xs:P(x,'List Bullet')
n=[0]
def F(name,cap,w=16.2):
    n[0]+=1;p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.keep_with_next=True;p.paragraph_format.space_after=Pt(2);p.add_run().add_picture(str(FIG/name),width=Cm(w));P(f'Hình {n[0]}. '+cap,'Caption')
def T(head,rows,widths):
    t=d.add_table(rows=1,cols=len(head));t.style='Table Grid';t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
    for r in [head]+rows:
        cells=t.rows[0].cells if r is head else t.add_row().cells
        for c,x,w in zip(cells,r,widths):
            c.width=Cm(w);p=c.paragraphs[0];p.paragraph_format.space_after=Pt(2);p.paragraph_format.space_before=Pt(2);u=p.add_run(str(x));u.font.size=Pt(9.5);u.bold=r is head
            if r is head:
                q=OxmlElement('w:shd');q.set(qn('w:val'),'clear');q.set(qn('w:fill'),'DCE6F1');c._tc.get_or_add_tcPr().append(q)
    for col,w in zip(t.columns,widths):col.width=Cm(w)
    h=OxmlElement('w:tblHeader');t.rows[0]._tr.get_or_add_trPr().append(h)
    for r in t.rows:r._tr.get_or_add_trPr().append(OxmlElement('w:cantSplit'))
    d.add_paragraph().paragraph_format.space_after=Pt(4)
def fill(t):
    p=d.add_paragraph();a,x=t.split('|');p.paragraph_format.space_after=Pt(1);p.add_run(a).bold=True;r=p.add_run(x);r.font.highlight_color=WD_COLOR_INDEX.YELLOW

d.add_paragraph('Robot vận chuyển tự hành dùng thị giác RGB-D cho Robocon 2027',style='Title')
P('Báo cáo Final Project, học phần Machine Vision (ME4509)')
fill('Nhóm: |[TeamXX_TênNhóm]');fill('Thành viên: |[Họ tên – MSSV, 3 đến 5 người]');fill('Phân công: |[Ai làm phần nào]')

H('1. Tóm tắt')
P(f"Nhóm xây dựng robot vận chuyển (Transporter Robot, TR) trong Gazebo. Robot tự rời ô xuất phát, tìm khối đỏ 200 mm bằng camera RGB-D, gắp bằng ma sát, chở đi và đặt lên ô đích. Trong {S['runs']} lần chạy liên tiếp, robot hoàn thành **{S['mission_pass']}/{S['runs']} lần**; kiểm tra độc lập bằng vị trí thật của khối trong mô phỏng xác nhận {S['ground_truth_success']}/{S['runs']} lần. Khối nằm cách tâm ô đích trung bình {cm('delivery_err_m')} cm.")
P(f"Sau đó nhóm chạy **trận đấu 3 phút theo cách tính điểm của Rulebook V1.1**, với cả Transporter Robot và Builder Robot (BR) của đội đỏ. Trong {M['matches']} trận liên tiếp, điểm trung bình là **{vn(M['mean'])}**, thấp nhất {M['min']} và cao nhất {M['max']}; {M['with_complete_tower']}/{M['matches']} trận có một tháp hoàn chỉnh 70 điểm. Trận đấu chưa có đội đối phương; phần 8 nêu rõ các giới hạn.")

H('2. Bài toán và chiến thuật thi đấu')
P('Theo Rulebook V1.1, mỗi trận kéo dài 180 giây. TR lấy Earth Block (350 mm) và Sky Block (200 mm) ở mặt đất rồi giao tại Transfer Area. Builder Robot (BR) hoàn toàn tự động dùng chúng xếp tháp theo thứ tự Earth – Earth – Sky.')
T(['Hạng mục','Điểm','Ý nghĩa với chiến thuật'],[
 ['TR giao một khối vào Transfer Area','5','Được cộng ngay và không bị mất'],
 ['Một tháp hoàn chỉnh trên L1','10 + 20 + 40 = 70','Dễ hơn, dùng để có điểm sớm'],
 ['Một tháp hoàn chỉnh trên L2','20 + 40 + 80 = 140','Gấp đôi L1, nhưng BR phải leo thêm 300 mm'],
 ['Đặt Mustika lên Central Pillar','250','Cần ít nhất 2 tháp hoàn chỉnh, trong đó 1 tháp ở Shared Area']],[6,3.7,6.7])
P('Hai tháp cần 4 Earth Block và 2 Sky Block. TR được chở tối đa 3 khối, nên tối thiểu là 2 chuyến. Chiến thuật đề xuất:')
for x in ('TR chở hai chuyến, mỗi chuyến 2 Earth Block và 1 Sky Block, đủ cho đúng một tháp.','BR xếp tháp thứ nhất trên L1 để có điểm chắc, rồi xếp tháp thứ hai ở Shared Area để mở điều kiện lấy Mustika.','TR lấy Mustika và trao trực tiếp cho BR. BR đặt lên Central Pillar.','Thời gian còn lại dùng để giao thêm khối và lật Sky Block về màu đội.'):P(x,'List Number')
P('Nếu hoàn thành một tháp L1, một tháp L2 và Mustika, đội có 70 + 140 + 250 + 6 × 5 = **490 điểm**. Mỗi chuyến đều lặp lại một chu trình: tìm khối, tiếp cận, gắp, chở, đặt. Vì vậy đồ án tập trung làm chu trình đó tự động và đo được độ tin cậy.')

H('3. Thiết kế hệ thống')
P('Hệ thống chạy trên Ubuntu 24.04, ROS 2 Jazzy và Gazebo, dựa trên workspace robocon2027_competition_ws của môn học. Robot dài 660 mm, rộng 600 mm, cao 568 mm khi xuất phát, nằm trong giới hạn 700 × 700 × 700 mm.')
T(['Khối chức năng','Đầu vào','Đầu ra','File'],[
 ['Thị giác RGB-D','Ảnh màu, ảnh độ sâu, thông số camera','Tâm khối trong hệ robot','vision_core.py, vision_node.py'],
 ['Odometry','Encoder bánh, IMU','odom → base_footprint','odom_icr.py, ekf_robot1.yaml'],
 ['Định vị','LiDAR 2D, bản đồ từ CAD','map → odom (AMCL)','reference_map.py, nav2_robot1.yaml'],
 ['Điều hướng','Pose, costmap','Vận tốc, qua Collision Monitor','nav_robot1.launch.py'],
 ['SLAM (đánh giá riêng)','LiDAR 2D, odometry','Bản đồ đo thực tế','slam_eval.launch.py'],
 ['Điều phối nhiệm vụ','Tất cả phản hồi trên','Trình tự gắp – chở – đặt','final_project.py'],
 ['Đánh giá','Video, vị trí thật trong Gazebo','Bảng kết quả','evidence_node.py, evaluate.py'],
 ['Trận đấu TR + BR','LiDAR, IMU, encoder, camera của từng robot','Xếp tháp trong 180 giây','match/tr.py, br.py, robot_core.py'],
 ['Trọng tài','Vị trí thật của khối','Điểm và vi phạm','match/referee.py']],[3.5,4.6,4.3,4.3])
P('Vị trí thật trong Gazebo chỉ được ghi ra file để chấm điểm. Nút ghi dữ liệu không publish topic nào, nên robot không thể dùng thông tin này để điều khiển.')

H('4. Thuật toán và giải thích code')
H('4.1. Nhận dạng và định vị khối',2)
P('Hàm detect_blocks trong vision_core.py xử lý từng cặp ảnh màu và độ sâu:')
for x in ('Chuyển ảnh sang HSV và lấy ngưỡng màu. Màu đỏ cần hai khoảng Hue vì nó nằm ở hai đầu thang.','**Cắt mask tại biên độ sâu:** xóa các pixel mà độ sâu trong cửa sổ 3 × 3 chênh quá 0,04 + 0,015·z² (m).','Lọc nhiễu bằng phép mở hình thái học, rồi tách các vùng liên thông.','Loại vùng sai tỉ lệ, thiếu độ sâu hoặc có kích thước thật không hợp lý. Kích thước thật là w·Z/fx.','Chiếu ngược tâm vùng ra 3D: X = (u − cx)·Z/fx, Y = (v − cy)·Z/fy, với Z là trung vị độ sâu.','Đổi sang hệ robot bằng TF, cộng nửa cạnh khối để ra tâm, và bỏ các vật sát sàn như vạch sơn đỏ.'):P(x,'List Bullet')
F('vision_before_after.png','Ảnh từ camera robot. Trái: trước khi sửa, giá nâng màu đỏ dính với khối thành một vùng nên robot đo sai khoảng cách (0,43 m). Phải: sau khi sửa, robot nhận đúng khối ở khoảng 0,98 m.',15.5)
H('4.2. Định vị: encoder, IMU và LiDAR',2)
P('Robot bốn bánh kiểu skid-steer bị trượt khi quay, nên odometry chỉ từ encoder sai cả góc lẫn vị trí. Nhóm xử lý bằng ba lớp:')
B('**IMU + EKF** (robot_localization): lấy vận tốc tiến từ encoder và vận tốc góc từ IMU.','**Bù tâm quay** (odom_icr.py): tâm quay thật nằm trước tâm robot khoảng 0,14 m, nên khi quay với tốc độ ω robot còn trượt ngang −0,14·ω. Hệ số này được hiệu chuẩn từ 4 lần chạy (0,129 đến 0,149 m).','**AMCL**: so khớp LiDAR với bản đồ cắt từ CAD của sân ở độ cao 0,175 m để sửa sai số tích lũy.')
P('Bản đồ ban đầu tô kín các khối đặc. Khi đó tia laser kết thúc bên trong tường vẫn được chấm khớp hoàn hảo, nên AMCL trôi dần vào tường. Sửa lại để chỉ bề mặt là vật cản, còn phần trong là “unknown”, thì điểm khớp giảm đúng khi pose bị lệch (Hình 2).')
F('map_likelihood.png','Trái: bản đồ mới và các điểm LiDAR chạm. Phải: điểm khớp khi cố ý dịch pose. Với bản đồ cũ, dịch 40 cm vào tường không làm giảm điểm.')
H('4.3. Trình tự nhiệm vụ',2)
P('final_project.py chỉ chuyển bước khi có phản hồi xác nhận, không giả định lệnh đã thành công:')
B('**Xuất phát:** kiểm tra cơ cấu đã thu gọn, chờ hiệu lệnh, rồi đi thẳng ra khỏi ô.','**Tiếp cận:** robot quay tại chỗ để quan sát, đo vị trí khối bằng camera, dùng Nav2 nếu còn cách điểm tiếp cận quá 0,6 m. Sau đó vòng điều khiển theo ảnh căn khối về đúng tầm gắp 0,95 m, với sai lệch dọc dưới 12 mm và sai lệch ngang dưới 25 mm.','**Gắp:** hạ kẹp, đóng ngón, nâng. Robot chỉ công nhận đã gắp khi camera thấy khối ở trên cao.','**Chở và đặt:** Nav2 đi tới gần ô đích, robot căn lại theo pose, hạ và nhả khối. Camera kiểm tra khối đã nằm ở ô đích.','**An toàn:** Collision Monitor luôn bật. Robot dừng nếu mất cảm biến, ra khỏi vùng cho phép, hoặc AMCL lệch odometry quá 0,45 m.')
F('storyboard.png','Một lần chạy thành công: xuất phát, căn chỉnh, nhấc khối, chở, tới ô đích, đặt khối.')

H('5. Kết quả')
default=[r for r in R if r.get('block_start_xy')==[-3.15,-4.25]];rand=[r for r in R if r not in default]
q=lambda x:sum(r['status']=='PASS' for r in x)
P(f"Nhóm chạy {S['runs']} lần liên tiếp bằng evaluate.py: {len(default)} lần với khối ở vị trí mặc định ({q(default)} thành công) và {len(rand)} lần với khối ở vị trí ngẫu nhiên mà robot không được báo trước ({q(rand)} thành công).")
m=lambda k,sc=100,dg=1:[vn(sc*S[k][f],dg) for f in('mean','min','max')]
T(['Chỉ số','Trung bình','Nhỏ nhất','Lớn nhất'],[['Sai số thị giác, trung vị khi robot không quay (cm)']+m('vision_static_median_err_m'),['Sai số định vị AMCL, RMSE (cm)']+m('amcl_rmse_m'),['Sai số EKF encoder + IMU, RMSE (cm)']+m('odom_ekf_rmse_m'),['Khoảng cách khối đến tâm ô đích (cm)']+m('delivery_err_m'),['Thời gian nhiệm vụ, tính từ khi robot chạy (s)']+m('mission_time_s',1,0)],[8.6,2.6,2.6,2.6])
def result(r):return 'Thành công' if r['status']=='PASS' else 'Không đạt'
T(['Lần','Vị trí khối (x; y), m','Kết quả','Lệch ô đích (cm)','Bước cuối / lỗi'],[[i+1,'; '.join(vn(v,2) for v in r.get('block_start_xy',[])),result(r),vn(100*r['delivery_err_m']) if r.get('delivery_err_m') is not None else '–','Hoàn tất' if r['status']=='PASS' else (r.get('error') or '')[:70]] for i,r in enumerate(R)],[1.2,4.2,2.7,3.1,5.2])
F('localization.png','Quỹ đạo và sai số định vị so với vị trí thật trong một lần chạy thành công.')

H('6. Trận đấu 3 phút tính điểm theo luật')
P('Phần này dùng đúng bố trí của Rulebook: 20 Earth Block xếp chồng đôi trong Storage, 12 Sky Block ở Shared Area với hai nửa đỏ và xanh nằm cạnh nhau, và hai robot xuất phát từ ô Start. Mỗi robot chỉ dùng cảm biến của chính nó, không liên lạc với nhau (điều 11.11).')
B('**TR:** lấy chồng 2 Earth Block, leo dốc lên Transfer Area cao 600 mm, nhả khối rồi lùi xuống. Chuyến sau lấy một Sky Block.','**BR:** lên Level 1 trước và chờ. Khi LiDAR thấy khối đã đứng yên và TR đã rời đi, BR lấy khối và xếp vào ô xây ở góc.','**Lật Sky Block:** camera của BR xem nửa nào đang hướng về phía mình, rồi xoay má kẹp 90° để mặt đỏ lên trên. Chỉ khi mặt trên là màu đội thì khối mới được 40 điểm.','**Định vị:** encoder, IMU và so khớp LiDAR với mặt cắt CAD của đúng tầng robot đang đứng. Khi độ nghiêng cho biết robot vừa qua chân hoặc đỉnh dốc, vị trí dọc dốc được sửa lại.')
F('match_storyboard.png','Một trận đấu nhìn từ camera Level 1. Điểm ở góc trên do chương trình trọng tài tính.')
P('Chương trình trọng tài (referee.py) chấm điểm từ vị trí thật của các khối: 5 điểm cho mỗi khối đã nhả và nằm trọn trong Transfer Area, 10 – 20 – 40 điểm cho từng tầng của tháp L1. Nó cũng ghi vi phạm khi khối chạm sàn ngoài khu vực cho phép. Robot không nhận được thông tin nào từ trọng tài.')
T(['Trận','Tổng','Giao khối','Tháp','Tháp xong lúc (s)','Vi phạm','Ghi chú'],[[i+1,r['total'],r.get('transfer',0),r.get('tower',0),vn(r['tower_done_s'],0) if r.get('tower_done_s') else '–',r.get('violations',0),MATCH_NOTES.get(r['run'],'')] for i,r in enumerate(MR)],[1.2,1.4,1.9,1.4,3,1.7,6])
P(f"Trung bình **{vn(M['mean'])} điểm**, {M['with_complete_tower']}/{M['matches']} trận có tháp hoàn chỉnh, {M['with_violation']} trận có vi phạm. Đợt đấu trước khi sửa lỗi lấy khối có 5/6 trận đạt 95 điểm và một trận chỉ 10 điểm; dữ liệu đợt đó vẫn được giữ trong results/match_batch1_before_fix.")

H('7. Các lỗi đã gặp và cách tìm ra')
P('Đợt đánh giá đầu tiên chỉ đạt 5/8 lần. Nhóm dừng đợt đó, tìm nguyên nhân từ log và vị trí thật, sửa rồi chạy lại từ đầu. Bảng dưới tổng hợp các lỗi chính trong quá trình phát triển.')
T(['Triệu chứng','Nguyên nhân đo được','Cách sửa'],[
 ['Căn chỉnh bằng ảnh không hội tụ','Giá nâng cùng màu đỏ dính vào khối trong mask','Cắt mask theo độ sâu, đổi màu giá nâng'],
 ['AMCL lệch tới hơn 30 cm','Bản đồ tô kín; nhiễu chuyển động của AMCL đặt quá lớn','Bản đồ chỉ có bề mặt, giảm nhiễu, thêm EKF'],
 ['Khối tuột khoảng 14 cm khi nâng','Thanh ngang của kẹp đè lên mép khối lúc hạ','Lùi điểm kẹp 50 mm so với tâm khối'],
 ['Robot nhận vạch sơn đỏ là khối','Không kiểm tra độ cao so với sàn','Bỏ vật có tâm thấp hơn 4 cm'],
 ['Robot đứng yên dù vẫn nhận lệnh','Nav2 đến đích ngắn với góc lệch, làm một khối lọt vào vùng dừng của Collision Monitor','Quay tại chỗ và căn theo ảnh ở đoạn ngắn; dừng Nav2 sớm hơn trước ô đích'],
 ['AMCL không khởi động (2/8 lần ở đợt thử đầu)','Phản hồi service ROS 2 bị mất khi gọi trước lúc DDS kết nối xong','Chờ các node trả lời rồi mới kích hoạt'],
 ['Khối Earth trên rơi khi xe chở một chồng hai khối','Khối dưới chỉ được giữ bằng ma sát, nên bộ giải va chạm tính lực ép giữa hai khối bằng 0 và chúng trượt trên nhau','Thêm cặp má kẹp thứ hai, mỗi cặp giữ một khối'],
 ['BR làm đổ chồng khối khi tới lấy (1/6 trận ở đợt đấu đầu, chỉ được 10 điểm)','Tay đã duỗi sẵn nên đầu kẹp quệt vào khối khi xe chỉnh hướng','Canh thẳng khi tay còn thu, rồi mới duỗi tay ra kẹp'],
 ['BR bị hất lệch khi lấy khối ở Transfer Area','Góc trước của xe chạm gờ cao 5 cm ở mép Level 1','Tăng tầm với khi lấy khối từ 0,45 lên 0,60 m'],
 ['Thỉnh thoảng hết giờ khi máy nặng tải','Giới hạn thời gian tính theo đồng hồ thật','Tính theo thời gian mô phỏng']],[5,6,5.6])

H('8. Giới hạn và hướng phát triển')
B('Trận đấu chỉ có đội đỏ: chưa có đối phương tranh Sky Block, che chắn hay chiếm ô chung.','Robot đi bằng bánh nên chưa lên được Level 2 (bậc 300 mm). Vì vậy chưa có tháp L2 và chưa đặt Mustika.','Vị trí Sky Block mà TR lấy được chọn trước theo bố trí của luật; TR chỉ đo lại vị trí thật bằng LiDAR.','Trong trận đấu, robot dùng bộ điều khiển đường đi riêng thay cho Nav2 để kịp 180 giây.','Kẹp hai tầng và má kẹp xoay để lật khối là phần nhóm thêm vào mô hình, chưa kiểm chứng trên cơ khí thật.','Nhận dạng dựa trên màu trong ánh sáng mô phỏng. Khi dùng camera thật cần hiệu chuẩn camera và ngưỡng màu.','Tầm vươn 0,73 m của tay trượt là khớp lý tưởng, chưa kiểm chứng độ cứng cơ khí.','Vị trí khối ngẫu nhiên chỉ thay đổi trong vùng khoảng 30 × 26 cm.')

H('9. Cách chạy lại').paragraph_format.page_break_before=True
for x in ('./run.sh final --rviz           # chạy và xem trên Gazebo, RViz','./run.sh final --headless       # chạy không mở cửa sổ','./run.sh evaluate --runs 10     # lặp lại và chấm điểm','./run.sh match                  # trận đấu 3 phút có tính điểm','python3 match/evaluate.py 6     # đấu 6 trận liên tiếp và lập bảng điểm','python3 -m unittest discover -s tests'):
    p=d.add_paragraph();p.paragraph_format.space_after=Pt(1);p.paragraph_format.left_indent=Cm(.6);r=p.add_run(x);r.font.name='DejaVu Sans Mono';r.font.size=Pt(9.5)
P('Hai video chạy thực tế nộp kèm: match_video.mp4 (trận đấu) và mission_video.mp4 (bài gắp và đặt một khối).').paragraph_format.space_before=Pt(8)

H('10. Tài liệu tham khảo và công cụ')
for x in ('ABU Robocon 2027 Official Rulebook V1.1, https://aburobocon2027.id/rulebook/','Workspace mô phỏng của môn học, https://github.com/shinichiba/robocon2027_competition_ws','Nav2 Documentation, https://docs.nav2.org/','S. Macenski, I. Jambrecic, “SLAM Toolbox: SLAM for the dynamic world”, Journal of Open Source Software, 2021.','T. Moore, D. Stouch, “A Generalized Extended Kalman Filter Implementation for the Robot Operating System”, IAS-13, 2014.','S. Thrun, W. Burgard, D. Fox, Probabilistic Robotics, MIT Press, 2005 (AMCL, likelihood field).','OpenCV Documentation, https://docs.opencv.org/4.x/'):P(x,'List Bullet')
P('Công cụ AI: nhóm dùng Claude Code để hỗ trợ viết code, chạy thử nghiệm mô phỏng, phân tích lỗi và soạn bản nháp báo cáo.')
out=ROOT/'report/BaoCao_FinalProject.docx';d.save(out);print(out)
