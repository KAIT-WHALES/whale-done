void delibaryPlan(Plan& plan) {
    const double side = robot().leftCourse ? 1.0 : -1.0;
    plan.step("1_ボトルデリバリー")