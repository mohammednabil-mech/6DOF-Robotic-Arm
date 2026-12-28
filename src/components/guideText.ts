export type GuideStage = 'wristCentre' | 'base' | 'triangle' | 'elbow' | 'wrist' | 'verification';
export type GuideLanguage = 'en' | 'ar';

export const GUIDE_TEXT: Record<GuideStage, { title: string; concept: Record<GuideLanguage, string>; formula: string }> = {
  wristCentre: {
    title: 'Wrist centre',
    concept: {
      en: 'The tool offset is removed first. The wrist centre is the point where the last three wrist axes meet.',
      ar: 'نزيل إزاحة الأداة أولاً. مركز المعصم هو نقطة تقاطع محاور المعصم الثلاثة الأخيرة.',
    },
    formula: 'p_wc = p_TCP − d6 · z6',
  },
  base: {
    title: 'Base angle',
    concept: {
      en: 'The base angle points the arm plane toward the wrist centre. A second branch points the base backward and uses a signed radial distance.',
      ar: 'توجّه زاوية القاعدة مستوى الذراع نحو مركز المعصم. الفرع الثاني يوجّه القاعدة للخلف ويستخدم مسافة شعاعية موقّعة.',
    },
    formula: 'theta1 = atan2(y_wc, x_wc);  r = ±sqrt(x_wc² + y_wc²)',
  },
  triangle: {
    title: 'Planar triangle',
    concept: {
      en: 'After accounting for the shoulder offset and height, the shoulder, elbow and wrist centre form a two-link triangle.',
      ar: 'بعد احتساب إزاحة الكتف وارتفاعه، يشكّل الكتف والمرفق ومركز المعصم مثلثاً بذراعين.',
    },
    formula: 'u = r − a1;  v = z_wc − d1;  D = sqrt(u² + v²);  cos(gamma) = (D² − a2² − d4²) / (2 a2 d4)',
  },
  elbow: {
    title: 'Shoulder and elbow',
    concept: {
      en: 'The two signs of the triangle angle create the elbow-up and elbow-down branches. Angles are mapped back through the DH offsets.',
      ar: 'إشارَتا زاوية المثلث تنتجان فرعي المرفق العلوي والسفلي. تُعاد الزوايا إلى متغيرات المفاصل مع تعويضات DH.',
    },
    formula: 'delta = ±gamma;  theta2 = atan2(v,u) − atan2(d4 sin(delta), a2 + d4 cos(delta));  theta3 = delta + pi/2',
  },
  wrist: {
    title: 'Wrist angles',
    concept: {
      en: 'The first three joints determine the wrist frame. The remaining orientation is decomposed using the Z-Y-Z rotation implied by this DH table.',
      ar: 'تحدد المفاصل الثلاثة الأولى إطار المعصم. ثم يُحلّل اتجاه الأداة باستخدام دوران Z-Y-Z الذي ينتج عن جدول DH هذا.',
    },
    formula: 'R_3^6 = (R_0^3)^T R_0^6 = Rz(theta4) Ry(theta5) Rz(theta6)',
  },
  verification: {
    title: 'Forward-kinematics check',
    concept: {
      en: 'Every analytic branch is sent through forward kinematics again. Position and orientation errors confirm that it reproduces the requested pose.',
      ar: 'يُعاد تمرير كل فرع تحليلي عبر الحركة الأمامية. يؤكد خطأا الموضع والاتجاه إعادة إنتاج الوضع المطلوب.',
    },
    formula: 'T_FK(q) ≈ T_target',
  },
};
