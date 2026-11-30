#!/usr/bin/env bash
# Regenerates the CJK fonts embedded in the round display firmware.
#
#   moto_font_cn_16 - every GB2312 hanzi and symbol plus printable ASCII.
#                     Small labels: humidity, status, navigation state.
#   moto_font_cn_20 - weather condition vocabulary for the 20 px line.
#   moto_font_cn_28 - weather vocabulary, the words the weather page prints
#                     around its readings, the connection lifecycle titles and
#                     the hanzi that appear in Chinese place names. The city is
#                     whatever the weather service returns, so the face has to
#                     carry a place-name set; the full GB2312 plane at 28 px is
#                     ~5 MB of glyphs and would overflow the app partition,
#                     while the city list below covers the prefecture-level
#                     names and every common place-name character.
#
# Source font is Source Han Sans SC (OFL), already vendored with LVGL, so the
# build needs no download and the licence allows embedding in hardware.
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
font="${repo_dir}/third_party/lvgl/scripts/built_in_font/SourceHanSansSC-Normal.otf"
assets="${repo_dir}/shared/nav_ui/assets"

cd "${repo_dir}"

# The whole GB2312 plane: 6763 hanzi plus punctuation, kana, Greek and Cyrillic
# rows. Generated rather than hand-listed, so no city name or new label can be
# missed and silently render as a blank box.
cjk="$(python -c "
import sys
sys.stdout.reconfigure(encoding='utf-8')
out = []
for hi in range(0xA1, 0xF8):
    for lo in range(0xA1, 0xFF):
        try:
            ch = bytes([hi, lo]).decode('gb2312')
        except UnicodeDecodeError:
            continue
        if len(ch) == 1:
            out.append(ch)
sys.stdout.write(''.join(dict.fromkeys(out)))
")"

weather='晴多云阴雨雪雷阵雾霾风沙尘浮扬暴特强小中大冰冻雹霜露夹转凉炎热寒伴有到'
lifecycle='连接手机正在建立成功准备出发选择目的地规划路线中已断开失败重试请稍候打开应用蓝牙搜索配对无信号等待网络'
weather_labels='当前温度湿度气力级东南西北偏微'

# Prefecture-level city names. Only used as a character source: duplicates are
# removed below, so the result is the set of hanzi a place name is built from
# (山州阳南东北江西海安平德新城乡口门宁化泉河湖石家市县区 and so on).
cities='北京上海天津重庆广州深圳成都杭州武汉西安南京苏州长沙郑州青岛沈阳大连厦门福州济南合肥昆明太原石家庄南昌贵阳兰州海口乌鲁木齐呼和浩特银川西宁拉萨南宁哈尔滨长春吉林无锡徐州常州南通连云港淮安盐城扬州镇江泰州宿迁温州嘉兴湖州绍兴金华衢州舟山台州丽水芜湖蚌埠淮南马鞍山淮北铜陵安庆黄山滁州阜阳宿州六安亳州池州宣城莆田三明泉州漳州南平龙岩宁德景德镇萍乡九江新余鹰潭赣州吉安宜春抚州上饶淄博枣庄东营烟台潍坊济宁泰安威海日照临沂德州聊城滨州菏泽开封洛阳平顶山安阳鹤壁新乡焦作濮阳许昌漯河三门峡南阳商丘信阳周口驻马店黄石十堰宜昌襄阳鄂州荆门孝感荆州黄冈咸宁随州恩施株洲湘潭衡阳邵阳岳阳常德张家界益阳郴州永州怀化娄底韶关珠海汕头佛山江门湛江茂名肇庆惠州梅州汕尾河源清远东莞中山潮州揭阳云浮柳州桂林梧州北海防城港钦州贵港玉林百色贺州河池来宾崇左三亚儋州自贡攀枝花泸州德阳绵阳广元遂宁内江乐山南充眉山宜宾广安达州雅安巴中资阳六盘水遵义安顺毕节铜仁曲靖玉溪保山昭通丽江普洱临沧楚雄红河文山西双版纳大理德宏怒江迪庆延安铜川宝鸡咸阳渭南汉中榆林安康商洛嘉峪关金昌白银天水武威张掖平凉酒泉庆阳定西陇南平安格尔木唐山秦皇岛邯郸邢台保定张家口承德沧州廊坊衡水大同阳泉长治晋城朔州晋中运城忻州临汾吕梁包头乌海赤峰通辽鄂尔多斯呼伦贝尔巴彦淖尔乌兰察布鞍山抚顺本溪丹东锦州营口阜新辽阳盘锦铁岭朝阳葫芦岛'

place_chars="$(python -c "
import sys
sys.stdout.reconfigure(encoding='utf-8')
seen = {}
for ch in sys.argv[1]:
    seen.setdefault(ch, None)
sys.stdout.write(''.join(seen))
" "${cities}")"

npx --yes lv_font_conv --font "$font" --size 16 --bpp 4 --format lvgl \
  --no-compress --symbols "$cjk" -r 0x20-0x7E \
  -o "${assets}/moto_font_cn_16.c"

npx --yes lv_font_conv --font "$font" --size 20 --bpp 4 --format lvgl \
  --no-compress --symbols "$weather" -r 0x20-0x7E \
  -o "${assets}/moto_font_cn_20.c"

npx --yes lv_font_conv --font "$font" --size 28 --bpp 4 --format lvgl \
  --no-compress --symbols "${place_chars}${weather}${weather_labels}${lifecycle}" \
  -r 0x20-0x7E \
  -o "${assets}/moto_font_cn_28.c"

echo "fonts regenerated in ${assets}"
echo "place-name hanzi: $(python -c "import sys; print(len(set(sys.argv[1])))" "${place_chars}")"
