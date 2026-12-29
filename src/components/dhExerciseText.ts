export type DHExerciseLanguage = 'en' | 'ar';

export const DH_EXERCISE_TEXT = {
  intro: {
    en: 'Assign each frame from the robot geometry. The reference is computed from this robot at q = 0; different DH tables may still describe the same motion.',
    ar: 'عيّن كل إطار اعتماداً على هندسة الروبوت. يُحسب المرجع من هذا الروبوت عند q = 0؛ وقد تصف جداول DH مختلفة الحركة نفسها.',
  },
  idleNote: {
    en: 'Start DH Frame Assignment from the Exercises card to begin the guided steps.',
    ar: 'ابدأ تمرين تعيين إطارات DH من بطاقة التمارين لبدء الخطوات الموجّهة.',
  },
  ruleReminder: {
    en: 'For standard DH, z(i−1) is the positive axis of joint i. Choose x(i) perpendicular to it, and place the x(i) line so it intersects z(i−1).',
    ar: 'في اصطلاح DH القياسي، يمثّل z(i−1) المحور الموجب للمفصل i. اختر x(i) عمودياً عليه، وضع خط x(i) بحيث يتقاطع مع z(i−1).',
  },
  frameAtZero: {
    en: 'The assigned frames are defined at the zero pose. They stay fixed in the viewport while the live robot moves.',
    ar: 'تُعرّف الإطارات المعيّنة عند وضع الصفر، وتبقى ثابتة في العرض أثناء حركة الروبوت.',
  },
  stageNotes: [
    {
      en: 'Frame 0 is given. Choose each remaining positive axis from ±X, ±Y, ±Z or enter a custom unit vector.',
      ar: 'الإطار 0 معطى. اختر اتجاه المحور الموجب لكل مفصل من ±X أو ±Y أو ±Z، أو أدخل متجه وحدة مخصصاً.',
    },
    {
      en: 'Assign frames 1–5. The tool frame 6 is given; your final DH transform must land on it.',
      ar: 'عيّن الإطارات 1–5. إطار الأداة 6 معطى؛ ويجب أن يصل إليه تحويل DH النهائي.',
    },
    {
      en: 'Compare your table only with the values derived from your own frame assignments.',
      ar: 'قارن جدولك فقط بالقيم المشتقة من تعيينات الإطارات التي أدخلتها.',
    },
    {
      en: 'The grader samples the configured joint limits and checks the final pose and every physical joint axis.',
      ar: 'يختبر المصحح وضعيات ضمن حدود المفاصل المضبوطة، ويتحقق من وضع الأداة النهائي ومن كل محور مفصل فعلي.',
    },
  ],
  definitions: [
    { symbol: 'θᵢ = qᵢ + offsetᵢ', en: 'rotation about z(i−1)', ar: 'دوران حول z(i−1)' },
    { symbol: 'dᵢ', en: 'translation along z(i−1)', ar: 'انتقال على z(i−1)' },
    { symbol: 'aᵢ', en: 'translation along x(i)', ar: 'انتقال على x(i)' },
    { symbol: 'αᵢ', en: 'rotation about x(i)', ar: 'دوران حول x(i)' },
  ],
  formulas: [
    'Aᵢ = Rz(θᵢ) · Tz(dᵢ) · Tx(aᵢ) · Rx(αᵢ)',
    'θᵢ = atan2((x(i−1) × xᵢ) · z(i−1), x(i−1) · xᵢ)',
    'dᵢ = (Oᵢ − O(i−1)) · z(i−1)',
    'aᵢ = (Oᵢ − O(i−1)) · xᵢ',
    'αᵢ = atan2((z(i−1) × zᵢ) · xᵢ, z(i−1) · zᵢ)',
  ],
  equivalence: {
    en: 'DH assignment is not unique. Parallel axes can let an origin slide along the axis, and equivalent x-axis sign choices can produce another valid table. We grade the resulting robot motion and joint axes, not table equality.',
    ar: 'تعيين DH ليس وحيداً. قد تسمح المحاور المتوازية بتحريك الأصل على المحور، كما قد تنتج اختيارات إشارة x المكافئة جدولاً آخر. نقيم حركة الروبوت ومحاور مفاصله، لا تطابق الجداول.',
  },
} as const;
